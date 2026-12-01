// LIFT UP - firmware, krok 2 (wersja 2.3-krok2)
//
// Co robi ta wersja:
//  - czyta czujnik tak czesto, jak pozwala petla (ok. 130-210 Hz), i dla
//    kazdej probki mierzy rzeczywisty czas od poprzedniej (micros),
//  - wyznacza pion zyroskopem + akcelerometrem (filtr Mahony),
//  - liczy powtorzenia: srednia i szczytowa predkosc fazy w gore, zakres
//    ruchu i czas (rep_detector.h), z korekta dryfu w kazdym ruchu,
//  - wysyla wynik przez Bluetooth: tekst (zgodny ze stara aplikacja)
//    i paczke binarna 12 bajtow (dla nowej aplikacji),
//  - tryb RAW: surowe probki jako CSV przez USB do nagrywania.
//
// Komendy (Serial Monitor z ustawieniem "New Line", albo BLE 19B10002):
//   DEBUG  - czytelny podglad 10x na sekunde (domyslnie)
//   RAW    - surowe dane CSV 208x na sekunde (do nagrywania)
//   STOP   - cisza na Serialu (wyniki powtorzen nadal sa wypisywane)
//   RESET  - nowa seria: licznik powtorzen od zera
//   CAL    - ponowna kalibracja (plytka musi lezec nieruchomo)

#include "LSM6DS3.h"
#include "Wire.h"
#include <ArduinoBLE.h>
#include "imu_fusion.h"
#include "rep_detector.h"

bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);

const char *FW_VERSION = "2.4-krok2";
const uint8_t ALGO_VERSION = 2;

LSM6DS3 myIMU(I2C_MODE, 0x6A);

// --- BLE ---
BLEService vbtService("19B10000-E8F2-537E-4F6C-D104768A1214");
// tekst: komunikaty stanu + "REP:3,V:0.45,T:620" (V = srednia predkosc fazy w gore)
BLECharacteristic dataCharacteristic("19B10001-E8F2-537E-4F6C-D104768A1214",
                                     BLERead | BLENotify, 40);
BLECharacteristic controlCharacteristic("19B10002-E8F2-537E-4F6C-D104768A1214",
                                        BLEWrite, 20);
// binarnie: 12 bajtow na powtorzenie (opis w sendRep)
BLECharacteristic repCharacteristic("19B10003-E8F2-537E-4F6C-D104768A1214",
                                    BLERead | BLENotify, 12);

// --- Rejestry czujnika (LSM6DS3TR-C) ---
const uint8_t REG_OUTX_L_G = 0x22;

// --- Probkowanie ---
const unsigned long MIN_PERIOD_US = 4800;  // max ok. 208 Hz (czujnik daje 416 Hz)
unsigned long lastSampleUs = 0;
unsigned long startUs = 0;
unsigned long sampleIndex = 0;
unsigned long rateStartUs = 0;            // do pomiaru sredniej czestotliwosci (INFO)
unsigned long rateSamples = 0;
unsigned long longGaps = 0;               // przerwy > 50 ms (np. przez Bluetooth)

// --- Stan pomiaru ---
liftup::Mahony fusion;
liftup::RestDetector rest;
liftup::RepDetector reps;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;  // dps
bool isStill = false;

// --- Tryb wyjscia ---
enum OutputMode { MODE_DEBUG, MODE_RAW, MODE_QUIET };
OutputMode mode = MODE_DEBUG;
unsigned long lastDebugMs = 0;
unsigned long samplesSinceDebug = 0;
float peakLiveV = 0;

// --- Ostatni odczyt (do wydruku) ---
float lastAx, lastAy, lastAz, lastGx, lastGy, lastGz, lastAVert;

char serialCmd[24];
int serialCmdLen = 0;

void setLed(bool on) {
#ifdef LED_GREEN
  digitalWrite(LED_GREEN, on ? LOW : HIGH);   // diody na XIAO swieca przy LOW
#endif
}

void sendStatus(const char *msg) {
  dataCharacteristic.writeValue(msg);
  if (Serial) {
    Serial.print("# ");
    Serial.println(msg);
  }
}

void setup() {
  Serial.begin(115200);
  // Czekamy na komputer max 2 s, potem program rusza i bez niego.
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { }

#ifdef LED_GREEN
  pinMode(LED_GREEN, OUTPUT);
  setLed(false);
#endif

  // Ustawienia czujnika - MUSZA byc przed begin().
  myIMU.settings.accelRange = 16;        // +-16 g
  myIMU.settings.accelSampleRate = 416;  // Hz (czytamy co ok. 5 ms)
  myIMU.settings.accelBandWidth = 200;   // Hz
  myIMU.settings.gyroRange = 2000;       // +-2000 st/s
  myIMU.settings.gyroSampleRate = 416;   // Hz

  if (myIMU.begin() != 0) {
    Serial.println("Blad: nie widze czujnika IMU!");
    while (1) { }
  }
  Wire.setClock(400000);

  if (!BLE.begin()) {
    Serial.println("Blad: nie udalo sie uruchomic BLE!");
    while (1) { }
  }
  BLE.setLocalName("Bartek-LiftUp");
  BLE.setAdvertisedService(vbtService);
  vbtService.addCharacteristic(dataCharacteristic);
  vbtService.addCharacteristic(controlCharacteristic);
  vbtService.addCharacteristic(repCharacteristic);
  BLE.addService(vbtService);
  dataCharacteristic.writeValue("BOOT");
  BLE.advertise();

  Serial.print("LIFT UP firmware ");
  Serial.println(FW_VERSION);
  Serial.println("BLE uruchomione. Urzadzenie widoczne jako 'Bartek-LiftUp'.");

  reps.quietWindow = 24;  // ok. 150-200 ms przy 130-210 Hz
  calibrate();
}

// Kalibracja: 1 s w bezruchu. Bias zyroskopu, dlugosc grawitacji, poczatkowy
// pion. Jesli plytka sie rusza - probuje dalej.
void calibrate() {
  sendStatus("CALIBRATING");
  setLed(false);
  Serial.println("Kalibracja: poloz plytke nieruchomo (dowolna strona do gory)...");

  const int N = 200;
  while (true) {
    double sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
    float gMax = 0;
    for (int i = 0; i < N; i++) {
      float ax, ay, az, gx, gy, gz;
      readIMU(ax, ay, az, gx, gy, gz);
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      float gn = sqrtf(gx * gx + gy * gy + gz * gz);
      if (gn > gMax) gMax = gn;
      delay(5);
      BLE.poll();
    }
    if (gMax > 15.0f) {
      Serial.println("Plytka sie ruszala, ponawiam kalibracje...");
      continue;
    }
    gyroBiasX = sgx / N; gyroBiasY = sgy / N; gyroBiasZ = sgz / N;
    float ax = sax / N, ay = say / N, az = saz / N;
    float gRef = sqrtf(ax * ax + ay * ay + az * az);
    rest.gRef = gRef;
    reps.gRef = gRef;

    fusion = liftup::Mahony();
    if (az < 0) { fusion.q0 = 0; fusion.q1 = 1; }
    fusion.kp = 20.0f;
    for (int i = 0; i < 400; i++) fusion.update(ax, ay, az, 0, 0, 0, 0.005f, true);
    fusion.kp = 2.0f;
    rest.calmCount = 0;
    reps.abortSegment();

    Serial.print("Kalibracja OK. Grawitacja: ");
    Serial.print(gRef, 4);
    Serial.print(" g, bias zyro [dps]: ");
    Serial.print(gyroBiasX, 2); Serial.print(", ");
    Serial.print(gyroBiasY, 2); Serial.print(", ");
    Serial.println(gyroBiasZ, 2);
    lastSampleUs = micros();
    rateStartUs = lastSampleUs;
    rateSamples = 0;
    sendStatus("READY");
    return;
  }
}

void loop() {
  BLE.poll();
  readSerialCommand();
  if (controlCharacteristic.written()) {
    char buf[21] = {0};
    int len = controlCharacteristic.valueLength();
    if (len > 20) len = 20;
    controlCharacteristic.readValue(buf, len);
    handleCommand(buf);
  }
  readSensor();
  output();
}

// Odczyt czujnika, gdy minelo >= 4,8 ms od poprzedniego. Rzeczywisty czas
// miedzy probkami (dt) idzie do obliczen, wiec nierowne odstepy nie psuja
// predkosci.
void readSensor() {
  unsigned long now = micros();
  if (now - lastSampleUs < MIN_PERIOD_US) return;
  float ax, ay, az, gx, gy, gz;
  if (!readIMU(ax, ay, az, gx, gy, gz)) return;
  float dt = (now - lastSampleUs) * 1e-6f;
  lastSampleUs = now;
  if (dt > 0.05f) {
    // Petla stala za dlugo (np. Bluetooth). Biezacego ruchu nie da sie
    // dokladnie policzyc - zaczynamy od nastepnej ciszy.
    longGaps++;
    reps.abortSegment();
    dt = 0.05f;
  }
  processSample(ax, ay, az, gx, gy, gz, dt);
}

// Odczyt 6 osi wprost z rejestrow (uzywany przy kalibracji).
bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t b[12];
  if (myIMU.readRegisterRegion(b, REG_OUTX_L_G, 12) != IMU_SUCCESS) return false;
  int16_t raw[6];
  for (int i = 0; i < 6; i++) raw[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  gx = myIMU.calcGyro(raw[0]);  gy = myIMU.calcGyro(raw[1]);  gz = myIMU.calcGyro(raw[2]);
  ax = myIMU.calcAccel(raw[3]); ay = myIMU.calcAccel(raw[4]); az = myIMU.calcAccel(raw[5]);
  return true;
}

// ---------------------------------------------------------------------------
// Jedna probka
// ---------------------------------------------------------------------------

void processSample(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;

  isStill = rest.update(ax, ay, az, gx, gy, gz);

  float an = sqrtf(ax * ax + ay * ay + az * az);
  bool accelOk = fabsf(an - rest.gRef) < 0.15f;
  fusion.kp = isStill ? 5.0f : 0.5f;
  fusion.update(ax, ay, az,
                gx * liftup::DEG2RAD, gy * liftup::DEG2RAD, gz * liftup::DEG2RAD,
                dt, accelOk);
  float aVert = fusion.verticalAccel(ax, ay, az, rest.gRef);  // g

  if (isStill) {
    // W bezruchu powoli douczamy bias zyroskopu i grawitacje.
    gyroBiasX += 0.01f * gx;
    gyroBiasY += 0.01f * gy;
    gyroBiasZ += 0.01f * gz;
    rest.gRef += 0.002f * (an - rest.gRef);
    reps.gRef = rest.gRef;
  }
  setLed(isStill);

  float gn = sqrtf(gx * gx + gy * gy + gz * gz);
  uint16_t endedBefore = reps.segEnded, droppedBefore = reps.segDropped;
  int n = reps.update(aVert, an, gn, dt);
  for (int i = 0; i < n; i++) sendRep(reps.reps[i]);
  // Diagnostyka: kazdy koniec ruchu, takze bez powtorzenia.
  if (Serial && mode == MODE_DEBUG) {
    if (reps.segEnded != endedBefore) {
      char line[96];
      snprintf(line, sizeof(line), "# koniec ruchu | powtorzen: %d | korekta dryfu: %+.2f m/s%s\n",
               n, reps.lastDrift, fabsf(reps.lastDrift) > reps.bigDriftMs ? " (duza)" : "");
      Serial.print(line);
    } else if (reps.segDropped != droppedBefore) {
      Serial.println("# ruch odrzucony (za dlugi albo niemozliwa predkosc)");
    }
  }

  if (fabsf(reps.liveV) > fabsf(peakLiveV)) peakLiveV = reps.liveV;
  lastAx = ax; lastAy = ay; lastAz = az;
  lastGx = gx; lastGy = gy; lastGz = gz;
  lastAVert = aVert;
  sampleIndex++;
  rateSamples++;
  samplesSinceDebug++;

  if (mode == MODE_RAW && Serial) {
    // t_ms,ax,ay,az,gx,gy,gz,a_pion,v,bezruch,cisza
    char line[128];
    snprintf(line, sizeof(line),
             "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.4f,%.3f,%d,%d\n",
             (unsigned long)((lastSampleUs - startUs) / 1000UL), ax, ay, az, gx, gy, gz,
             aVert, reps.liveV, isStill ? 1 : 0, reps.quiet ? 1 : 0);
    Serial.print(line);
  }
}

static uint16_t clampU16(float x) {
  if (x < 0) return 0;
  if (x > 65535) return 65535;
  return (uint16_t)(x + 0.5f);
}

// Wynik powtorzenia: Serial + BLE.
// Paczka binarna (little-endian), 12 bajtow:
//   0-1 numer, 2-3 srednia [mm/s], 4-5 szczyt [mm/s], 6-7 zakres [mm],
//   8-9 czas fazy w gore [ms], 10 wersja algorytmu, 11 flagi
void sendRep(const liftup::Rep &r) {
  uint16_t f[5] = {r.number, clampU16(r.meanVel * 1000), clampU16(r.peakVel * 1000),
                   clampU16(r.rom * 1000), clampU16(r.duration * 1000)};
  uint8_t pkt[12];
  for (int i = 0; i < 5; i++) { pkt[2 * i] = f[i] & 0xFF; pkt[2 * i + 1] = f[i] >> 8; }
  pkt[10] = ALGO_VERSION;
  pkt[11] = r.flags;
  repCharacteristic.writeValue(pkt, 12);

  char txt[24];
  snprintf(txt, sizeof(txt), "REP:%u,V:%.2f,T:%u", r.number, r.meanVel, f[4]);
  dataCharacteristic.writeValue(txt);

  if (Serial) {
    char line[128];
    snprintf(line, sizeof(line),
             "# POWT %u | srednia %.2f m/s | szczyt %.2f m/s | zakres %.0f cm | czas %.2f s%s\n",
             r.number, r.meanVel, r.peakVel, r.rom * 100, r.duration,
             (r.flags & liftup::REP_FLAG_BIG_DRIFT) ? " | duzy dryf" : "");
    Serial.print(line);
  }
}

void output() {
  if (!Serial || mode != MODE_DEBUG) return;
  unsigned long ms = millis();
  if (ms - lastDebugMs < 100) return;
  float hz = samplesSinceDebug * 1000.0f / (ms - lastDebugMs);
  lastDebugMs = ms;
  samplesSinceDebug = 0;

  char line[140];
  snprintf(line, sizeof(line),
           "przechyl: %5.1f st | a_pion: %+.3f g | v: %+.2f m/s | max v: %+.2f | %s | %3.0f Hz\n",
           fusion.tiltDeg(), lastAVert, reps.liveV, peakLiveV,
           reps.inSegment ? "ruch " : (reps.quiet ? "cisza" : "czeka"), hz);
  Serial.print(line);
  peakLiveV = 0;
}

void readSerialCommand() {
  while (Serial && Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialCmdLen > 0) {
        serialCmd[serialCmdLen] = 0;
        handleCommand(serialCmd);
        serialCmdLen = 0;
      }
    } else if (serialCmdLen < (int)sizeof(serialCmd) - 1) {
      serialCmd[serialCmdLen++] = toupper(c);
    }
  }
}

void handleCommand(const char *cmd) {
  if (strcmp(cmd, "RAW") == 0) {
    mode = MODE_RAW;
    Serial.println("# RAW start");
    startUs = micros();
    Serial.println("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,a_pion_g,v_ms,bezruch,cisza");
  } else if (strcmp(cmd, "DEBUG") == 0) {
    mode = MODE_DEBUG;
    Serial.println("# DEBUG");
  } else if (strcmp(cmd, "STOP") == 0) {
    mode = MODE_QUIET;
    Serial.println("# STOP");
  } else if (strcmp(cmd, "RESET") == 0) {
    // Nowa seria. Kalibracja nie jest juz potrzebna (pion liczy sie na biezaco),
    // wiec sztanga nie musi lezec nieruchomo.
    reps.resetSet();
    sendStatus("RESET_OK");
  } else if (strcmp(cmd, "CAL") == 0) {
    calibrate();
  } else if (strcmp(cmd, "INFO") == 0) {
    Serial.print("# firmware "); Serial.println(FW_VERSION);
    // srednia od poprzedniego INFO (albo od kalibracji)
    float el = (micros() - rateStartUs) * 1e-6f;
    Serial.print("# srednia czestotliwosc [Hz]: "); Serial.println(el > 0 ? rateSamples / el : 0, 1);
    rateStartUs = micros();
    rateSamples = 0;
    Serial.print("# przerwy > 50 ms: "); Serial.println((float)longGaps, 0);
    Serial.print("# blad pionu (bias) [g]: "); Serial.println(reps.aBias, 4);
  } else {
    Serial.print("# Nieznana komenda: ");
    Serial.println(cmd);
  }
}
