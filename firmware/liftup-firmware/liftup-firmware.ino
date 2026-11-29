// LIFT UP - firmware, krok 1 (wersja 2.0-krok1)
//
// Co robi ta wersja:
//  - czyta czujnik ze stala czestotliwoscia 200 Hz (zamiast ok. 50 Hz),
//  - wyznacza pion zyroskopem + akcelerometrem (filtr Mahony), wiec przechylenie
//    plytki nie psuje pomiaru,
//  - wykrywa bezruch (zielona dioda swieci, gdy plytka lezy nieruchomo),
//  - tryb RAW: wysyla surowe probki jako CSV przez USB do nagrywania.
//
// Czego jeszcze NIE robi: liczenia powtorzen. Nowy licznik (z korekta dryfu)
// przyjdzie w kroku 2. W tej wersji aplikacja na telefonie polaczy sie,
// ale nie pokaze powtorzen.
//
// Komendy (Serial Monitor z ustawieniem "New Line", albo BLE 19B10002):
//   DEBUG  - czytelny podglad 10x na sekunde (domyslnie)
//   RAW    - surowe dane CSV 200x na sekunde (do nagrywania)
//   STOP   - cisza na Serialu
//   CAL    - ponowna kalibracja (plytka musi lezec nieruchomo)
//   RESET  - to samo co CAL (zgodnosc ze stara aplikacja)

#include "LSM6DS3.h"
#include "Wire.h"
#include <ArduinoBLE.h>
#include "imu_fusion.h"

bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);

const char *FW_VERSION = "2.1-krok1";
const int ALGO_VERSION = 2;

LSM6DS3 myIMU(I2C_MODE, 0x6A);

// --- BLE (te same UUID co wczesniej) ---
BLEService vbtService("19B10000-E8F2-537E-4F6C-D104768A1214");
BLECharacteristic dataCharacteristic("19B10001-E8F2-537E-4F6C-D104768A1214",
                                     BLERead | BLENotify, 40);
BLECharacteristic controlCharacteristic("19B10002-E8F2-537E-4F6C-D104768A1214",
                                        BLEWrite, 20);

// --- Probkowanie ---
const unsigned long PERIOD_US = 5000;   // 5 ms = 200 Hz
unsigned long nextSampleUs = 0;
unsigned long lastSampleUs = 0;

// --- Stan pomiaru ---
liftup::Mahony fusion;
liftup::RestDetector rest;
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;  // dps
float velocity = 0;          // m/s, w pionie (tylko do podgladu w kroku 1)
float peakVelocity = 0;      // najwieksza |v| od ostatniego wydruku
bool isStill = false;

// --- Tryb wyjscia ---
enum OutputMode { MODE_DEBUG, MODE_RAW, MODE_QUIET };
OutputMode mode = MODE_DEBUG;
unsigned long lastDebugMs = 0;
unsigned long samplesSinceDebug = 0;

// --- Ostatni odczyt (do wydruku) ---
float lastAx, lastAy, lastAz, lastGx, lastGy, lastGz, lastAVert;

// Bufor komendy z Serial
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
  // Czekamy na komputer max 2 s. Bez komputera (powerbank, bateria) program
  // rusza dalej, zamiast zawiesic sie jak w starej wersji.
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) { }

#ifdef LED_GREEN
  pinMode(LED_GREEN, OUTPUT);
  setLed(false);
#endif

  // Ustawienia czujnika - MUSZA byc przed begin().
  myIMU.settings.accelRange = 16;        // +-16 g (zapas na uderzenia)
  myIMU.settings.accelSampleRate = 416;  // Hz
  myIMU.settings.accelBandWidth = 200;   // Hz
  myIMU.settings.gyroRange = 2000;       // +-2000 stopni/s
  myIMU.settings.gyroSampleRate = 416;   // Hz

  if (myIMU.begin() != 0) {
    Serial.println("Blad: nie widze czujnika IMU!");
    while (1) { }
  }
  Wire.setClock(400000);  // szybszy I2C, zeby odczyt 6 wartosci miescil sie w 5 ms

  if (!BLE.begin()) {
    Serial.println("Blad: nie udalo sie uruchomic BLE!");
    while (1) { }
  }
  BLE.setLocalName("Bartek-LiftUp");
  BLE.setAdvertisedService(vbtService);
  vbtService.addCharacteristic(dataCharacteristic);
  vbtService.addCharacteristic(controlCharacteristic);
  BLE.addService(vbtService);
  dataCharacteristic.writeValue("BOOT");
  BLE.advertise();

  Serial.print("LIFT UP firmware ");
  Serial.println(FW_VERSION);
  Serial.println("BLE uruchomione. Urzadzenie widoczne jako 'Bartek-LiftUp'.");

  calibrate();

  lastSampleUs = micros();
  nextSampleUs = lastSampleUs + PERIOD_US;
}

// Kalibracja: 1 s w bezruchu. Liczy bias zyroskopu i dlugosc wektora
// grawitacji, ustawia poczatkowy pion. Jesli plytka sie rusza - probuje dalej.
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
    // Za duzy obrot w trakcie = ktos ruszal plytka. Probujemy jeszcze raz.
    if (gMax > 15.0f) {
      Serial.println("Plytka sie ruszala, ponawiam kalibracje...");
      continue;
    }
    gyroBiasX = sgx / N; gyroBiasY = sgy / N; gyroBiasZ = sgz / N;
    float ax = sax / N, ay = say / N, az = saz / N;
    float gRef = sqrtf(ax * ax + ay * ay + az * az);
    rest.gRef = gRef;

    // Poczatkowy pion: jesli plytka lezy "do gory nogami", startujemy od
    // obrotu o 180 stopni, zeby filtr nie utknal.
    fusion = liftup::Mahony();
    if (az < 0) { fusion.q0 = 0; fusion.q1 = 1; }
    // Szybkie dociagniecie pionu do zmierzonej grawitacji.
    fusion.kp = 20.0f;
    for (int i = 0; i < 400; i++) fusion.update(ax, ay, az, 0, 0, 0, 0.005f, true);
    fusion.kp = 2.0f;

    velocity = 0;
    peakVelocity = 0;
    rest.calmCount = 0;

    Serial.print("Kalibracja OK. Grawitacja: ");
    Serial.print(gRef, 4);
    Serial.print(" g, bias zyro [dps]: ");
    Serial.print(gyroBiasX, 2); Serial.print(", ");
    Serial.print(gyroBiasY, 2); Serial.print(", ");
    Serial.println(gyroBiasZ, 2);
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

  // Czekamy na kolejna probke (co 5 ms).
  unsigned long now = micros();
  if ((long)(now - nextSampleUs) < 0) return;

  float dt = (now - lastSampleUs) * 1e-6f;
  lastSampleUs = now;
  nextSampleUs += PERIOD_US;
  // Jesli cos (np. BLE) zatrzymalo petle na dluzej, nie nadrabiamy - zaczynamy od nowa.
  if ((long)(now - nextSampleUs) > (long)(4 * PERIOD_US)) nextSampleUs = now + PERIOD_US;
  if (dt > 0.05f) dt = 0.05f;

  processSample(dt);
  samplesSinceDebug++;
  output(now);
}

// Odczyt wszystkich 6 osi jednym transferem I2C (12 bajtow od rejestru
// OUTX_L_G = 0x22: najpierw zyroskop X,Y,Z, potem akcelerometr X,Y,Z).
// Szesc osobnych odczytow bylo za wolne - petla dawala ok. 110 Hz zamiast 200.
bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  uint8_t b[12];
  if (myIMU.readRegisterRegion(b, 0x22, 12) != IMU_SUCCESS) return false;
  int16_t raw[6];
  for (int i = 0; i < 6; i++) raw[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  gx = myIMU.calcGyro(raw[0]);  gy = myIMU.calcGyro(raw[1]);  gz = myIMU.calcGyro(raw[2]);
  ax = myIMU.calcAccel(raw[3]); ay = myIMU.calcAccel(raw[4]); az = myIMU.calcAccel(raw[5]);
  return true;
}

void processSample(float dt) {
  float ax, ay, az, gx, gy, gz;
  if (!readIMU(ax, ay, az, gx, gy, gz)) return;
  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;

  isStill = rest.update(ax, ay, az, gx, gy, gz);

  // Akcelerometr pomaga wyznaczac pion tylko, gdy pokazuje mniej wiecej
  // sama grawitacje. W bezruchu ufamy mu mocniej.
  float an = sqrtf(ax * ax + ay * ay + az * az);
  bool accelOk = fabsf(an - rest.gRef) < 0.15f;
  fusion.kp = isStill ? 5.0f : 0.5f;
  fusion.update(ax, ay, az,
                gx * liftup::DEG2RAD, gy * liftup::DEG2RAD, gz * liftup::DEG2RAD,
                dt, accelOk);

  float aVert = fusion.verticalAccel(ax, ay, az, rest.gRef);  // g

  if (isStill) {
    velocity = 0;
    // W bezruchu powoli douczamy bias zyroskopu i grawitacje (zmiany temperatury).
    gyroBiasX += 0.01f * gx;
    gyroBiasY += 0.01f * gy;
    gyroBiasZ += 0.01f * gz;
    rest.gRef += 0.002f * (an - rest.gRef);
  } else {
    velocity += aVert * 9.81f * dt;
  }
  if (fabsf(velocity) > fabsf(peakVelocity)) peakVelocity = velocity;

  setLed(isStill);

  lastAx = ax; lastAy = ay; lastAz = az;
  lastGx = gx; lastGy = gy; lastGz = gz;
  lastAVert = aVert;
}

void output(unsigned long nowUs) {
  if (!Serial) return;

  if (mode == MODE_RAW) {
    // t_us,ax,ay,az,gx,gy,gz,a_pion,v,bezruch
    // ax..az w g (surowe), gx..gz w dps (po odjeciu biasu), a_pion w g, v w m/s
    char line[120];
    snprintf(line, sizeof(line),
             "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.4f,%.3f,%d\n",
             nowUs, lastAx, lastAy, lastAz, lastGx, lastGy, lastGz,
             lastAVert, velocity, isStill ? 1 : 0);
    Serial.print(line);
    return;
  }

  if (mode == MODE_DEBUG) {
    unsigned long ms = millis();
    if (ms - lastDebugMs < 100) return;
    float hz = samplesSinceDebug * 1000.0f / (ms - lastDebugMs);
    lastDebugMs = ms;
    samplesSinceDebug = 0;

    char line[120];
    snprintf(line, sizeof(line),
             "przechyl: %5.1f st | a_pion: %+.3f g | v: %+.2f m/s | max v: %+.2f | bezruch: %s | %3.0f Hz\n",
             fusion.tiltDeg(), lastAVert, velocity, peakVelocity,
             isStill ? "TAK" : "nie", hz);
    Serial.print(line);
    peakVelocity = 0;
  }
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
    Serial.println("t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,a_pion_g,v_ms,bezruch");
  } else if (strcmp(cmd, "DEBUG") == 0) {
    mode = MODE_DEBUG;
    Serial.println("# DEBUG");
  } else if (strcmp(cmd, "STOP") == 0) {
    mode = MODE_QUIET;
    Serial.println("# STOP");
  } else if (strcmp(cmd, "CAL") == 0 || strcmp(cmd, "RESET") == 0) {
    calibrate();
    if (strcmp(cmd, "RESET") == 0) sendStatus("RESET_OK");
    lastSampleUs = micros();
    nextSampleUs = lastSampleUs + PERIOD_US;
  } else {
    Serial.print("# Nieznana komenda: ");
    Serial.println(cmd);
  }
}
