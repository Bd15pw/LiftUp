// LIFT UP - firmware dla M5StickS3 (wersja 4.2-sticks3)
//
// Co robi ta wersja:
//  - od 4.2: drugi modul MX RATSTER (plik mx_ratster.h): stick jako myszka
//    Bluetooth, ktora co 30-60 s rusza kursorem o 2 piksele i wraca,
//    zeby status w Teams zostal zielony; na ekranie szczur w garniturze
//    (pisze = ON, spi = OFF),
//  - od 4.1: ekran startowy MODULY (lista modulow urzadzenia, na razie
//    jeden: LIFT UP; kolejne dopisuje sie w tablicy MODULES) + pozycja
//    WYLACZ (wylaczenie z menu, z potwierdzeniem); kolory jak flagIQ.lab,
//  - modul LIFT UP ma swoje menu: LIFT / JUMP / RSI (RSI na razie "wkrotce")
//    i pozycje "< MODULY" (powrot do ekranu startowego),
//  - tryb LIFT: pomiar predkosci ciezaru (ten sam algorytm co na XIAO,
//    pliki imu_fusion.h, rep_detector.h, lift_pipeline.h): srednia i szczytowa predkosc
//    fazy w gore, zakres ruchu, licznik powtorzen, spadek predkosci w serii,
//  - tryb JUMP: wysokosc skoku (jump_detector.h): urzadzenie na pasie
//    (predkosc odbicia) albo na kostce (czas lotu),
//  - wynik na ekranie + przez Bluetooth do aplikacji (ten sam protokol co
//    na XIAO, wiec aplikacja vbt-tracker.html dziala bez zmian),
//  - przez USB: podglad (DEBUG) i surowe dane CSV (RAW) do nagrywania.
//  - od 3.3: start serii po ustawieniu sie (4 s spokoju -> pik + zielony
//    ekran "GOTOWE"), zdjecie sztangi ze stojaka nie liczy sie jako
//    powtorzenie, tempo (faza w dol / pauza / faza w gore) kazdego powtorzenia.
//  - od 4.0 (poprawki po pierwszym tescie na silowni):
//    * wolny ruch nie jest juz brany za bezruch (wczesniej predkosc wolnych
//      powtorzen wychodzila zla i podobna dla wszystkich),
//    * wynik powtorzenia od razu po dojsciu do gory (wczesniej po serii),
//    * JUMP: na pasie wysokosc z predkosci odbicia (jak platforma
//      dynamometryczna), na kostce z czasu lotu z lepszym wykrywaniem
//      ladowania; B przytrzymaj 1 s = pas / kostka,
//    * nagrywanie surowych danych w pamieci (komenda DUMP przez USB).
//
// Przyciski (A = KEY1, B = KEY2):
//   MODULY i MENU LIFT UP: B = nastepna pozycja, A = wybierz
//   WYLACZ: A = tak, wylacz / B = anuluj
//   LIFT:  A = nowa seria (licznik od zera, czeka na ustawienie sie)
//          A przytrzymaj 1 s = kalibracja (urzadzenie musi lezec nieruchomo)
//          B = powrot do menu
//          B przytrzymaj 1 s = start z GORY (przysiad, lawka) / z DOLU
//          (martwy ciag, wyciag, zarzut); zapamietywane po wylaczeniu
//   JUMP:  A = nowa seria, B = powrot do menu
//          B przytrzymaj 1 s = urzadzenie na PASIE / na KOSTCE (zapamietywane)
//   Przycisk zasilania (bok): 1x = wlacz / restart, 2x szybko = wylacz
//   (od 4.1 mozna tez wylaczyc z menu: MODULY -> WYLACZ).
//
// Komendy (Serial Monitor 115200, "New Line", albo BLE 19B10002):
//   DEBUG, RAW, STOP, RESET, CAL, INFO - jak w wersji dla XIAO,
//   MODE - urzadzenie odsyla MODE:LIFT / MODE:JUMP / MODE:MENU,
//   LIFT, JUMP - przejscie do trybu (z telefonu),
//   START:GORA, START:DOL - skad zaczyna sie powtorzenie,
//   HOLD:4 - ile sekund spokoju przed startem serii (0.5-10),
//   PAS, KOSTKA - gdzie jest urzadzenie w trybie JUMP,
//   DUMP - wyslij nagranie z pamieci (CSV), RECCLR - wyczysc nagranie.
//
// Bluetooth 19B10001 (tekst): REP:3,V:0.45,T:620 (LIFT),
//   JUMP:2,H:34.5,T:530 (JUMP: wysokosc cm, czas lotu ms), zaraz po nim
//   JX:L31.2,O34.5 (wysokosc z lotu i z predkosci odbicia, 0 = brak),
//   PLACE:PAS / PLACE:KOSTKA, MODE:..., READY itd.
//   SET:WAIT (czeka na ustawienie sie), SET:GO (gotowe, liczy powtorzenia),
//   START:GORA / START:DOL, HOLD:4.0 (ustawienia).

#include <M5Unified.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <esp_sleep.h>
#include "lift_pipeline.h"
#include "jump_detector.h"
#include "raw_recorder.h"

const char *FW_VERSION = "4.2-sticks3";
// 3 = start serii po ustawieniu sie + tempo
// 4 = poprawka: wolny ruch nie jest brany za bezruch, wynik zaraz po powtorzeniu
const uint8_t ALGO_VERSION = 4;
Preferences prefs;                // ustawienia zapamietane po wylaczeniu

// ---------------------------------------------------------------------------
// Bluetooth (te same UUID i format co na XIAO)
// ---------------------------------------------------------------------------
#define SERVICE_UUID "19B10000-E8F2-537E-4F6C-D104768A1214"
#define DATA_UUID    "19B10001-E8F2-537E-4F6C-D104768A1214"
#define CONTROL_UUID "19B10002-E8F2-537E-4F6C-D104768A1214"
#define REP_UUID     "19B10003-E8F2-537E-4F6C-D104768A1214"

BLEServer *bleServer = nullptr;
BLECharacteristic *dataChar = nullptr;
BLECharacteristic *controlChar = nullptr;
BLECharacteristic *repChar = nullptr;
volatile bool bleConnected = false;
volatile bool bleRestartAdv = false;
// komenda z telefonu: zapisywana w watku Bluetooth, wykonywana w loop()
char bleCmd[21];
volatile bool bleCmdReady = false;

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { bleConnected = true; }
  void onDisconnect(BLEServer *) override {
    bleConnected = false;
    bleRestartAdv = true;   // po rozlaczeniu znow widoczny dla telefonu
  }
};

class ControlCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    auto v = c->getValue();
    size_t n = v.length();
    if (n > 20) n = 20;
    for (size_t i = 0; i < n; i++) bleCmd[i] = toupper(v.c_str()[i]);
    bleCmd[n] = 0;
    bleCmdReady = true;
  }
};

// ---------------------------------------------------------------------------
// Pomiar
// ---------------------------------------------------------------------------
liftup::LiftPipeline lift;              // caly tor pomiaru LIFT (lift_pipeline.h)
liftup::RepDetector &reps = lift.reps;
liftup::Mahony &fusion = lift.fusion;
liftup::RecorderRing rec;               // nagrywanie surowych danych (raw_recorder.h)
bool calibrated = false;

uint32_t lastSampleUs = 0;
uint32_t startUs = 0;
uint32_t rateStartUs = 0;
unsigned long rateSamples = 0;
unsigned long longGaps = 0;

// Seria (do ekranu)
const int MAX_BARS = 12;
float setVel[MAX_BARS];      // srednie predkosci ostatnich powtorzen
int setVelCount = 0;         // ile jest w tablicy
float bestVel = 0;           // najlepsza srednia predkosc w serii
liftup::Rep lastRep = {0, 0, 0, 0, 0, 0, 0, 0};
float lastCalmShown = -1;    // do odswiezania paska "ustaw sie"
bool hasRep = false;

// Skoki (tryb JUMP)
liftup::JumpDetector jumps;
float setJump[MAX_BARS];     // wysokosci ostatnich skokow [cm]
int setJumpCount = 0;
float bestJump = 0;          // najlepszy skok w serii [cm]
bool hasJump = false;
float lastAccNorm = 1.0f;
uint16_t shownRejects = 0;       // ile odrzucen juz pokazano
unsigned long rejectShownMs = 0; // kiedy pokazano ostatnie odrzucenie

// Wyjscie na USB
enum OutputMode { MODE_DEBUG, MODE_RAW, MODE_QUIET };
OutputMode mode = MODE_QUIET;   // domyslnie cisza (USB nie musi byc podlaczone)
unsigned long lastDebugMs = 0;
unsigned long samplesSinceDebug = 0;
float peakLiveV = 0;
float lastAVert = 0;
char serialCmd[24];
int serialCmdLen = 0;

// ---------------------------------------------------------------------------
// Ekran
// ---------------------------------------------------------------------------
// SCR_HOME = ekran startowy z lista modulow, SCR_MENU = menu modulu LIFT UP,
// SCR_POWEROFF = pytanie "wylaczyc?".
enum Screen { SCR_HOME, SCR_MENU, SCR_LIFT, SCR_JUMP, SCR_SOON, SCR_POWEROFF };
Screen screen = SCR_HOME;

// Moduly urzadzenia. Nowy modul = nowa linia w tej tablicy + funkcja,
// ktora go uruchamia (jak openLiftUp). Pozycja WYLACZ jest zawsze ostatnia
// i nie trzeba jej tu dopisywac.
struct Module {
  const char *name;     // napis na przycisku
  const char *info;     // krotki opis pod spodem (na ekranie MODULY)
  void (*open)();       // co zrobic po wybraniu
};
void openLiftUp();
void openRatster();
const Module MODULES[] = {
  {"LIFT UP", "sztanga / skok", openLiftUp},
  {"MX RATSTER", "myszka BT, Teams zielony", openRatster},
};
const int MODULE_COUNT = sizeof(MODULES) / sizeof(MODULES[0]);
const int HOME_COUNT = MODULE_COUNT + 1;   // + WYLACZ
int homeIndex = 0;

// Menu modulu LIFT UP (ostatnia pozycja = powrot do listy modulow)
const char *MENU_ITEMS[] = {"LIFT", "JUMP", "RSI", "< MODULY"};
const int MENU_COUNT = 4;
const int MENU_BACK = 3;
int menuIndex = 0;
int soonIndex = 1;

M5Canvas canvas(&M5.Display);
bool screenDirty = true;
unsigned long lastDrawMs = 0;
// Ekran wysylamy paskami po 15 linii, jeden pasek na obrot petli.
// Wyslanie calego ekranu naraz zajmuje kilkanascie ms i gubiloby probki.
const int BAND_H = 15;
int bandY = -1;              // -1 = nic do wyslania
int batteryPct = -1;
unsigned long lastBatteryMs = 0;

// Kolory jak w grafikach flagIQ.lab (RGB565 = format kolorow ekranu).
// Zeby zmienic kolor: wpisz "#RRGGBB to RGB565" w wyszukiwarke albo popros
// mnie - wystarczy podmienic liczby ponizej.
const uint16_t COL_BG = 0x0862;      // #0E0E12 prawie czarne tlo
const uint16_t COL_CARD = 0x18C4;    // #1A1A22 tlo przyciskow
const uint16_t COL_LINE = 0x2946;    // #2A2A35 linie, ramki
const uint16_t COL_PINK = 0xF8F1;    // #FF1F8E glowny roz (zaznaczenie)
const uint16_t COL_PINK_L = 0xFB78;  // #FF6EC7 jasny roz (akcenty)
const uint16_t COL_PINK_D = 0x38A6;  // #3C1630 ciemny roz (tlo ostrzezen)
const uint16_t COL_TEXT = 0xFFFF;    // bialy
const uint16_t COL_DIM = 0x8C53;     // #8A8A99 szary tekst pomocniczy
// Strefy predkosci zostaja niebieski / bursztynowy / czerwony - to
// informacja (szybko / srednio / wolno), nie ozdoba.
const uint16_t COL_BLUE = 0x2D7F;    // >= 0.8 m/s
const uint16_t COL_AMBER = 0xFD20;   // >= 0.4 m/s
const uint16_t COL_RED = 0xF8A2;     // < 0.4 m/s
const uint16_t COL_GREEN = 0x07E0;

#include "mx_ratster.h"   // modul MX RATSTER (myszka Bluetooth)
bool ratsterMode = false;   // true = stick uruchomiony jako MX RATSTER

uint16_t zoneColor(float v) {
  if (v >= 0.8f) return COL_BLUE;
  if (v >= 0.4f) return COL_AMBER;
  return COL_RED;
}

// ---------------------------------------------------------------------------

void sendText(const char *msg) {
  if (dataChar) {
    dataChar->setValue((uint8_t *)msg, strlen(msg));
    if (bleConnected) dataChar->notify();
  }
}

void sendStatus(const char *msg) {
  sendText(msg);
  if (Serial && mode != MODE_RAW) {
    Serial.print("# ");
    Serial.println(msg);
  }
}

void setupBle() {
  BLEDevice::init("Bartek-LiftUp");
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new ServerCb());
  BLEService *svc = bleServer->createService(SERVICE_UUID);

  dataChar = svc->createCharacteristic(
      DATA_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  dataChar->addDescriptor(new BLE2902());

  controlChar = svc->createCharacteristic(
      CONTROL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  controlChar->setCallbacks(new ControlCb());

  repChar = svc->createCharacteristic(
      REP_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  repChar->addDescriptor(new BLE2902());

  svc->start();
  sendText("BOOT");

  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);   // nazwa trafia do drugiej paczki (brak miejsca)
  BLEDevice::startAdvertising();
}

// Czujnik BMI270: M5Unified zostawia akcelerometr na 100 Hz, zyroskop na
// 200 Hz. Ustawiamy akcelerometr tez na 200 Hz (rejestr ACC_CONF = 0x40:
// ODR 200 Hz, usrednianie 4 probek, tryb wydajny). Zakres zostaje +-8 g,
// bo pod taki zakres M5Unified przelicza odczyt.
void setupImuRate() {
  const uint8_t BMI270_ADDR = 0x68;
  M5.In_I2C.writeRegister8(BMI270_ADDR, 0x40, 0xA9, 400000);
  M5.In_I2C.writeRegister8(BMI270_ADDR, 0x42, 0xA9, 400000);  // zyro 200 Hz (bez zmian)
  delay(20);
}

// Odczyt nowej probki. Zwraca false, gdy czujnik nie ma jeszcze nowej.
bool readImu(float &ax, float &ay, float &az, float &gx, float &gy, float &gz, uint32_t &us) {
  auto mask = M5.Imu.update();
  if (!(mask & m5::IMU_Class::sensor_mask_accel)) return false;
  auto d = M5.Imu.getImuData();
  ax = d.accel.x; ay = d.accel.y; az = d.accel.z;   // g
  gx = d.gyro.x;  gy = d.gyro.y;  gz = d.gyro.z;    // st/s
  us = d.usec;
  return true;
}

void setup() {
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  M5.begin(cfg);
  M5.Display.setRotation(1);       // poziomo, 240 x 135
  M5.Display.setBrightness(90);
  canvas.setColorDepth(16);
  canvas.createSprite(M5.Display.width(), M5.Display.height());

  // Modul MX RATSTER startuje zamiast LIFT UP (inny Bluetooth, bez czujnika)
  prefs.begin("liftup", false);
  if (prefs.getUChar("boot", 0) == 1) {
    ratsterMode = true;
    ratsterSetup();
    return;
  }
  ratsterReportFailure();

  if (!M5.Imu.isEnabled()) {
    M5.Display.fillScreen(COL_RED);
    M5.Display.setTextColor(COL_TEXT);
    M5.Display.drawString("Blad: brak czujnika IMU", 10, 60, &fonts::Font2);
    Serial.println("Blad: nie widze czujnika IMU!");
    while (true) delay(1000);
  }
  setupImuRate();
  setupBle();
  M5.BtnA.setHoldThresh(1000);   // "przytrzymaj A" = 1 s
  M5.BtnB.setHoldThresh(1000);
  M5.Speaker.setVolume(160);

  reps.quietWindow = 30;  // ok. 150 ms przy 200 Hz
  rec.begin();            // nagrywanie surowych danych w pamieci
  reps.startFromTop = prefs.getBool("fromTop", true);
  jumps.onBelt = prefs.getBool("onBelt", true);
  reps.holdS = prefs.getFloat("holdS", 4.0f);
  reps.resetSet();

  Serial.print("LIFT UP firmware ");
  Serial.println(FW_VERSION);
  Serial.println("BLE uruchomione. Urzadzenie widoczne jako 'Bartek-LiftUp'.");
  screenDirty = true;
}

// ---------------------------------------------------------------------------
// Kalibracja: ok. 1 s w bezruchu. Bias zyroskopu, dlugosc grawitacji,
// poczatkowy pion. Jesli urzadzenie sie rusza - probuje dalej.
// ---------------------------------------------------------------------------
void drawCalibrating(const char *line2) {
  M5.Display.fillScreen(COL_BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(COL_AMBER, COL_BG);
  M5.Display.drawString("KALIBRACJA", 120, 45, &fonts::Font4);
  M5.Display.setTextColor(COL_TEXT, COL_BG);
  M5.Display.drawString(line2, 120, 85, &fonts::Font2);
  M5.Display.setTextDatum(top_left);
}

void calibrate() {
  sendStatus("CALIBRATING");
  drawCalibrating("Poloz urzadzenie nieruchomo");
  Serial.println("Kalibracja: poloz urzadzenie nieruchomo...");

  const int N = 200;
  while (true) {
    double sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
    float gMax = 0;
    int i = 0;
    unsigned long t0 = millis();
    while (i < N && millis() - t0 < 3000) {
      float ax, ay, az, gx, gy, gz;
      uint32_t us;
      if (!readImu(ax, ay, az, gx, gy, gz, us)) { delay(1); continue; }
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      float gn = sqrtf(gx * gx + gy * gy + gz * gz);
      if (gn > gMax) gMax = gn;
      i++;
    }
    if (i < N || gMax > 15.0f) {
      drawCalibrating("Ruszalo sie - jeszcze raz...");
      Serial.println("Urzadzenie sie ruszalo, ponawiam kalibracje...");
      delay(300);
      continue;
    }
    float ax = sax / N, ay = say / N, az = saz / N;
    float gRef = sqrtf(ax * ax + ay * ay + az * az);
    lift.calibrate(ax, ay, az, sgx / N, sgy / N, sgz / N);
    rec.addCal(ax, ay, az, sgx / N, sgy / N, sgz / N);

    Serial.print("Kalibracja OK. Grawitacja: ");
    Serial.print(gRef, 4);
    Serial.print(" g, bias zyro [dps]: ");
    Serial.print(lift.gyroBiasX, 2); Serial.print(", ");
    Serial.print(lift.gyroBiasY, 2); Serial.print(", ");
    Serial.println(lift.gyroBiasZ, 2);
    lastSampleUs = micros();
    rateStartUs = lastSampleUs;
    rateSamples = 0;
    calibrated = true;
    sendStatus("READY");
    reps.resetSet();          // po kalibracji czekamy na ustawienie sie
    sendStatus("SET:WAIT");
    screenDirty = true;
    return;
  }
}

// Aplikacja na telefonie przelacza widok wg tego komunikatu.
void sendMode() {
  // ekran MODULY i pytanie o wylaczenie aplikacja widzi jako MENU
  sendText(screen == SCR_LIFT ? "MODE:LIFT" : screen == SCR_JUMP ? "MODE:JUMP" : "MODE:MENU");
}

void newSet() {
  reps.resetSet();
  setVelCount = 0;
  bestVel = 0;
  hasRep = false;
  jumps.resetSet();
  setJumpCount = 0;
  bestJump = 0;
  hasJump = false;
  rec.event(liftup::REC_EV_NEWSET);
  sendStatus("RESET_OK");
  if (screen == SCR_LIFT) sendStatus("SET:WAIT");
  lastCalmShown = -1;
  screenDirty = true;
}

// Seria gotowa: pik, zielony ekran, wiadomosc do telefonu.
void onArmed() {
  sendStatus("SET:GO");
  M5.Speaker.tone(2200, 120);
  screenDirty = true;
}

void sendSettings() {
  sendText(reps.startFromTop ? "START:GORA" : "START:DOL");
  sendText(jumps.onBelt ? "PLACE:PAS" : "PLACE:KOSTKA");
  char b[16];
  snprintf(b, sizeof(b), "HOLD:%.1f", reps.holdS);
  sendText(b);
}

void setStartFromTop(bool top) {
  reps.startFromTop = top;
  prefs.putBool("fromTop", top);
  sendSettings();
  newSet();
}

// JUMP: gdzie jest urzadzenie (pas = predkosc odbicia, kostka = czas lotu)
void setOnBelt(bool belt) {
  jumps.onBelt = belt;
  prefs.putBool("onBelt", belt);
  sendSettings();
  screenDirty = true;
}

void goLift() {
  screen = SCR_LIFT;
  rec.mode = liftup::REC_MODE_LIFT;
  screenDirty = true;
  if (!calibrated) calibrate();
  lastSampleUs = micros();
  reps.abortSegment();
}

// Modul LIFT UP: wejscie do jego menu (LIFT / JUMP / RSI)
void openLiftUp() {
  screen = SCR_MENU;
  menuIndex = 0;
  screenDirty = true;
}

// Wylaczenie urzadzenia z menu. M5.Power.powerOff() odcina zasilanie przez
// uklad zasilania sticka. Wlaczenie: boczny przycisk zasilania.
void powerOffNow() {
  sendStatus("POWER_OFF");
  M5.Speaker.tone(1200, 80);
  delay(120);
  M5.Speaker.tone(800, 120);
  prefs.end();                          // ustawienia na pewno zapisane
  M5.Display.fillScreen(COL_BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(COL_PINK, COL_BG);
  M5.Display.drawString("LIFT UP", 120, 52, &fonts::Font4);
  M5.Display.setTextColor(COL_DIM, COL_BG);
  M5.Display.drawString("Wylaczam...", 120, 88, &fonts::Font2);
  delay(800);
  M5.Display.setBrightness(0);
  M5.Power.powerOff();
  // Gdyby uklad zasilania nie wylaczyl (np. podlaczone USB): powiedz co
  // zrobic i usnij gleboko - obudzi go boczny przycisk zasilania.
  delay(500);
  M5.Display.setBrightness(90);
  M5.Display.fillScreen(COL_BG);
  M5.Display.setTextColor(COL_TEXT, COL_BG);
  M5.Display.drawString("Odlacz USB albo", 120, 55, &fonts::Font2);
  M5.Display.drawString("2x boczny przycisk", 120, 78, &fonts::Font2);
  delay(3000);
  M5.Display.setBrightness(0);
  M5.Display.sleep();
  esp_deep_sleep_start();
}

void goJump() {
  screen = SCR_JUMP;
  rec.mode = liftup::REC_MODE_JUMP;
  screenDirty = true;
  lastSampleUs = micros();
  sendStatus("JUMP_READY");
}

// ---------------------------------------------------------------------------
// Petla glowna
// ---------------------------------------------------------------------------
void loop() {
  if (ratsterMode) {
    ratsterLoop();
    return;
  }
  M5.update();
  handleButtons();
  readSerialCommand();
  if (bleCmdReady) {
    char cmd[21];
    memcpy(cmd, bleCmd, sizeof(cmd));
    bleCmdReady = false;
    handleCommand(cmd);
  }
  if (bleRestartAdv) {
    bleRestartAdv = false;
    BLEDevice::startAdvertising();
    screenDirty = true;
  }

  if (screen == SCR_LIFT && calibrated) readSensor();
  if (screen == SCR_JUMP) readSensorJump();
  debugOutput();
  updateScreen();
}

void handleButtons() {
  Screen before = screen;
  handleButtonsScreen();
  if (screen != before) sendMode();
}

void handleButtonsScreen() {
  switch (screen) {
    case SCR_HOME:
      if (M5.BtnB.wasClicked()) {
        homeIndex = (homeIndex + 1) % HOME_COUNT;
        screenDirty = true;
      }
      if (M5.BtnA.wasClicked()) {
        if (homeIndex < MODULE_COUNT) MODULES[homeIndex].open();
        else screen = SCR_POWEROFF;
        screenDirty = true;
      }
      break;

    case SCR_POWEROFF:
      if (M5.BtnA.wasClicked()) powerOffNow();
      if (M5.BtnB.wasClicked()) {
        screen = SCR_HOME;
        screenDirty = true;
      }
      break;

    case SCR_MENU:
      if (M5.BtnB.wasClicked()) {
        menuIndex = (menuIndex + 1) % MENU_COUNT;
        screenDirty = true;
      }
      if (M5.BtnA.wasClicked()) {
        if (menuIndex == MENU_BACK) {
          screen = SCR_HOME;
        } else if (menuIndex == 0) {
          goLift();
        } else if (menuIndex == 1) {
          goJump();
        } else {
          screen = SCR_SOON;
          soonIndex = menuIndex;
        }
        screenDirty = true;
      }
      break;

    case SCR_LIFT:
      if (M5.BtnA.wasHold()) {
        calibrate();
      } else if (M5.BtnA.wasClicked()) {
        newSet();
      }
      if (M5.BtnB.wasHold()) {
        setStartFromTop(!reps.startFromTop);
      } else if (M5.BtnB.wasClicked()) {
        screen = SCR_MENU;
        screenDirty = true;
      }
      break;

    case SCR_JUMP:
      if (M5.BtnA.wasClicked()) newSet();
      if (M5.BtnB.wasHold()) {
        setOnBelt(!jumps.onBelt);
      } else if (M5.BtnB.wasClicked()) {
        screen = SCR_MENU;
        screenDirty = true;
      }
      break;

    case SCR_SOON:
      if (M5.BtnA.wasClicked() || M5.BtnB.wasClicked()) {
        screen = SCR_MENU;
        screenDirty = true;
      }
      break;
  }
}

// Nowa probka z czujnika (200 Hz). Rzeczywisty czas miedzy probkami (dt)
// idzie do obliczen, wiec nierowne odstepy nie psuja predkosci.
void readSensor() {
  float ax, ay, az, gx, gy, gz;
  uint32_t us;
  if (!readImu(ax, ay, az, gx, gy, gz, us)) return;
  float dt = (uint32_t)(us - lastSampleUs) * 1e-6f;
  lastSampleUs = us;
  if (dt <= 0) return;
  if (dt > 0.05f) {
    // Petla stala za dlugo. Biezacego ruchu nie da sie dokladnie policzyc -
    // zaczynamy od nastepnej ciszy.
    longGaps++;
    reps.abortSegment();
    rec.event(liftup::REC_EV_GAP);
    dt = 0.05f;
  }
  processSample(ax, ay, az, gx, gy, gz, dt);
}

void processSample(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
  rec.add(ax, ay, az, gx, gy, gz, dt);
  bool wasInSegment = reps.inSegment;
  uint16_t endedBefore = reps.segEnded;
  int n = lift.process(ax, ay, az, gx, gy, gz, dt);
  float aVert = lift.lastAVert;
  if (reps.justArmed) { onArmed(); rec.event(liftup::REC_EV_ARMED); }
  for (int i = 0; i < n; i++) onRep(reps.reps[i]);
  // pasek "ustaw sie" odswiezamy co 0,5 s
  if (reps.setState == liftup::RepDetector::WAIT_CALM) {
    float c = floorf(reps.calmTime * 2) / 2;
    if (c != lastCalmShown) { lastCalmShown = c; screenDirty = true; }
  }
  if (wasInSegment != reps.inSegment) screenDirty = true;   // napis "RUCH"

  if (Serial && mode == MODE_DEBUG && reps.segEnded != endedBefore) {
    char line[96];
    snprintf(line, sizeof(line), "# koniec ruchu | powtorzen: %d | korekta dryfu: %+.2f m/s%s\n",
             n, reps.lastDrift, fabsf(reps.lastDrift) > reps.bigDriftMs ? " (duza)" : "");
    Serial.print(line);
  }

  if (fabsf(reps.liveV) > fabsf(peakLiveV)) peakLiveV = reps.liveV;
  lastAVert = aVert;
  rateSamples++;
  samplesSinceDebug++;

  if (Serial && mode == MODE_RAW) {
    // t_ms,ax,ay,az,gx,gy,gz,a_pion,v,bezruch,cisza
    char line[128];
    snprintf(line, sizeof(line),
             "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.4f,%.3f,%d,%d\n",
             (unsigned long)((lastSampleUs - startUs) / 1000UL), ax, ay, az, gx, gy, gz,
             aVert, reps.liveV, lift.isStill ? 1 : 0, reps.quiet ? 1 : 0);
    Serial.print(line);
  }
}

// Tryb JUMP: bez kalibracji. Czas lotu z dlugosci wektora przyspieszenia
// (nie zalezy od obrotu), predkosc odbicia liczona od spokojnego stania
// (pion ustalany na nowo przed kazdym skokiem).
void readSensorJump() {
  float ax, ay, az, gx, gy, gz;
  uint32_t us;
  if (!readImu(ax, ay, az, gx, gy, gz, us)) return;
  float dt = (uint32_t)(us - lastSampleUs) * 1e-6f;
  lastSampleUs = us;
  if (dt <= 0) return;
  if (dt > 0.05f) { longGaps++; dt = 0.05f; rec.event(liftup::REC_EV_GAP); }
  float an = sqrtf(ax * ax + ay * ay + az * az);
  lastAccNorm = an;
  rec.add(ax, ay, az, gx, gy, gz, dt);
  int stateBefore = jumps.state;
  if (jumps.updateFull(ax, ay, az, gx, gy, gz, dt)) onJump(jumps.last);
  if (jumps.rejectCount != shownRejects) onJumpRejected();
  if ((stateBefore == 0) != (jumps.state == 0)) screenDirty = true;   // napis "lot"
  rateSamples++;
  samplesSinceDebug++;

  if (Serial && mode == MODE_RAW) {
    // t_ms,ax,ay,az,gx,gy,gz,a_norm,stan_skoku
    char line[128];
    snprintf(line, sizeof(line), "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.4f,%d\n",
             (unsigned long)((lastSampleUs - startUs) / 1000UL), ax, ay, az, gx, gy, gz,
             an, jumps.state);
    Serial.print(line);
  }
}

const char *rejectText(int r) {
  switch (r) {
    case liftup::JumpDetector::REJ_SHORT: return "za krotki";
    case liftup::JumpDetector::REJ_LONG: return "za dlugi";
    case liftup::JumpDetector::REJ_NOT_FREEFALL: return "malo lotu";
    default: return "";
  }
}

// Skok odrzucony: powod na ekranie (5 s) i na USB - do strojenia progow.
void onJumpRejected() {
  shownRejects = jumps.rejectCount;
  rejectShownMs = millis();
  screenDirty = true;
  if (Serial && mode != MODE_RAW) {
    char line[128];
    snprintf(line, sizeof(line), "# ODRZUCONY SKOK: %s | lot %.0f ms | niewazkosc %.0f%%\n",
             rejectText(jumps.lastReject), jumps.rejectFlightS * 1000, jumps.rejectLowPct);
    Serial.print(line);
  }
}

// Nowy skok: ekran + Bluetooth + USB.
void onJump(const liftup::Jump &j) {
  rec.event(liftup::REC_EV_JUMP);
  float cm = j.heightM * 100.0f;
  hasJump = true;
  if (cm > bestJump) bestJump = cm;
  if (setJumpCount == MAX_BARS) {
    memmove(setJump, setJump + 1, sizeof(float) * (MAX_BARS - 1));
    setJumpCount--;
  }
  setJump[setJumpCount++] = cm;
  screenDirty = true;

  char txt[40];
  snprintf(txt, sizeof(txt), "JUMP:%u,H:%.1f,T:%u", j.number, cm,
           (unsigned)(j.flightS * 1000 + 0.5f));
  sendText(txt);
  // obie metody: L = z czasu lotu, O = z predkosci odbicia (0 = brak) [cm]
  snprintf(txt, sizeof(txt), "JX:L%.1f,O%.1f", j.hFlightM * 100, j.hTakeoffM * 100);
  sendText(txt);

  if (Serial && mode != MODE_RAW) {
    char line[160];
    snprintf(line, sizeof(line),
             "# SKOK %u | wynik %.1f cm (%s) | z lotu %.1f cm (lot %.0f ms) | z odbicia %.1f cm (v %.2f m/s) | kontakt %.0f ms\n",
             j.number, cm, (jumps.onBelt && j.hTakeoffM > 0) ? "odbicie" : "lot",
             j.hFlightM * 100, j.flightS * 1000, j.hTakeoffM * 100, j.vTakeoff, j.contactS * 1000);
    Serial.print(line);
  }
}

static uint16_t clampU16(float x) {
  if (x < 0) return 0;
  if (x > 65535) return 65535;
  return (uint16_t)(x + 0.5f);
}

// Nowe powtorzenie: ekran + Bluetooth + USB.
// Paczka binarna (little-endian), 16 bajtow:
//   0-1 numer, 2-3 srednia [mm/s], 4-5 szczyt [mm/s], 6-7 zakres [mm],
//   8-9 czas fazy w gore [ms], 10 wersja algorytmu, 11 flagi,
//   12-13 czas fazy w dol [ms], 14-15 pauza na dole [ms] (od wersji 3)
void onRep(const liftup::Rep &r) {
  rec.event(liftup::REC_EV_REP);
  lastRep = r;
  hasRep = true;
  if (r.meanVel > bestVel) bestVel = r.meanVel;
  if (setVelCount == MAX_BARS) {
    memmove(setVel, setVel + 1, sizeof(float) * (MAX_BARS - 1));
    setVelCount--;
  }
  setVel[setVelCount++] = r.meanVel;
  screenDirty = true;

  uint16_t f[5] = {r.number, clampU16(r.meanVel * 1000), clampU16(r.peakVel * 1000),
                   clampU16(r.rom * 1000), clampU16(r.duration * 1000)};
  uint8_t pkt[16];
  for (int i = 0; i < 5; i++) { pkt[2 * i] = f[i] & 0xFF; pkt[2 * i + 1] = f[i] >> 8; }
  pkt[10] = ALGO_VERSION;
  pkt[11] = r.flags;
  uint16_t ecc = clampU16(r.eccS * 1000), pause = clampU16(r.pauseS * 1000);
  pkt[12] = ecc & 0xFF; pkt[13] = ecc >> 8;
  pkt[14] = pause & 0xFF; pkt[15] = pause >> 8;
  repChar->setValue(pkt, 16);
  if (bleConnected) repChar->notify();

  char txt[40];
  snprintf(txt, sizeof(txt), "REP:%u,V:%.2f,T:%u", r.number, r.meanVel, f[4]);
  sendText(txt);

  if (Serial && mode != MODE_RAW) {
    char line[128];
    snprintf(line, sizeof(line),
             "# POWT %u | srednia %.2f m/s | szczyt %.2f m/s | zakres %.0f cm | "
             "tempo %.1f-%.1f-%.1f s (dol-pauza-gora) | TUT %.1f s%s\n",
             r.number, r.meanVel, r.peakVel, r.rom * 100, r.eccS, r.pauseS, r.duration,
             r.eccS + r.pauseS + r.duration,
             (r.flags & liftup::REP_FLAG_BIG_DRIFT) ? " | duzy dryf" : "");
    Serial.print(line);
  }
}

// ---------------------------------------------------------------------------
// Rysowanie
// ---------------------------------------------------------------------------
void drawTopBar(const char *title) {
  canvas.setTextDatum(top_left);
  canvas.setTextColor(COL_DIM);
  canvas.drawString(title, 4, 2, &fonts::Font2);
  // Bluetooth
  canvas.setTextDatum(top_right);
  canvas.setTextColor(bleConnected ? COL_GREEN : COL_DIM);   // polaczony = zielony
  canvas.drawString(bleConnected ? "BT ok" : "BT --", 190, 2, &fonts::Font2);
  // Bateria
  char b[8];
  if (batteryPct >= 0) snprintf(b, sizeof(b), "%d%%", batteryPct);
  else snprintf(b, sizeof(b), "--%%");
  canvas.setTextColor(batteryPct >= 0 && batteryPct < 20 ? COL_RED : COL_DIM);
  canvas.drawString(b, 236, 2, &fonts::Font2);
  canvas.drawFastHLine(0, 19, canvas.width(), COL_LINE);
}

// Jeden przycisk menu (zaokraglony). Zaznaczony = rozowy z bialym napisem.
void drawMenuButton(int y, int h, const char *label, bool sel, bool small) {
  if (sel) canvas.fillRoundRect(14, y, 212, h, h / 2, COL_PINK);
  else {
    canvas.fillRoundRect(14, y, 212, h, h / 2, COL_CARD);
    canvas.drawRoundRect(14, y, 212, h, h / 2, COL_LINE);
  }
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(sel ? COL_TEXT : (small ? COL_DIM : COL_TEXT));
  canvas.drawString(label, 120, y + h / 2 + 1, small ? &fonts::Font2 : &fonts::Font4);
}

// Lista przewijana: widac 'visible' pozycji, zaznaczona zawsze na ekranie.
int listFirst(int index, int count, int visible) {
  int first = index - visible + 1;
  if (first < 0) first = 0;
  if (first > count - visible) first = count - visible;
  return first < 0 ? 0 : first;
}

void drawHints() {
  canvas.setTextDatum(bottom_center);
  canvas.setTextColor(COL_DIM);
  canvas.drawString("B: dalej    A: wybierz", 120, 134, &fonts::Font2);
}

// Ekran startowy: moduly + WYLACZ
void drawHome() {
  drawTopBar("MODULY");
  const int VISIBLE = 2;   // + opis modulu pod spodem; reszta przewija sie B
  int first = listFirst(homeIndex, HOME_COUNT, VISIBLE);
  for (int k = 0; k < VISIBLE && first + k < HOME_COUNT; k++) {
    int i = first + k;
    int y = 25 + k * 31;
    bool sel = (i == homeIndex);
    if (i < MODULE_COUNT) {
      drawMenuButton(y, 28, MODULES[i].name, sel, false);
    } else {
      drawMenuButton(y + 3, 22, "WYLACZ", sel, true);
    }
  }
  // opis zaznaczonego modulu
  if (homeIndex < MODULE_COUNT) {
    canvas.setTextDatum(bottom_center);
    canvas.setTextColor(COL_PINK_L);
    canvas.drawString(MODULES[homeIndex].info, 120, 116, &fonts::Font2);
  }
  drawHints();
}

void drawMenu() {
  drawTopBar("LIFT UP");
  const int VISIBLE = 3;
  int first = listFirst(menuIndex, MENU_COUNT, VISIBLE);
  for (int k = 0; k < VISIBLE && first + k < MENU_COUNT; k++) {
    int i = first + k;
    bool back = (i == MENU_BACK);
    drawMenuButton(25 + k * 31 + (back ? 3 : 0), back ? 22 : 28, MENU_ITEMS[i],
                   i == menuIndex, back);
  }
  drawHints();
}

void drawPowerOff() {
  drawTopBar("WYLACZ");
  canvas.fillRoundRect(14, 28, 212, 60, 10, COL_PINK_D);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COL_TEXT);
  canvas.drawString("Wylaczyc?", 120, 50, &fonts::Font4);
  canvas.setTextColor(COL_PINK_L);
  canvas.drawString("wlaczysz bocznym przyciskiem", 120, 76, &fonts::Font2);
  canvas.fillRoundRect(14, 98, 103, 26, 13, COL_PINK);
  canvas.drawRoundRect(123, 98, 103, 26, 13, COL_LINE);
  canvas.setTextColor(COL_TEXT);
  canvas.drawString("A: TAK", 65, 112, &fonts::Font2);
  canvas.setTextColor(COL_DIM);
  canvas.drawString("B: NIE", 174, 112, &fonts::Font2);
}

void drawSoon() {
  drawTopBar(MENU_ITEMS[soonIndex]);
  canvas.setTextDatum(middle_center);
  canvas.setTextColor(COL_TEXT);
  canvas.drawString(MENU_ITEMS[soonIndex], 120, 55, &fonts::Font4);
  canvas.setTextColor(COL_AMBER);
  canvas.drawString("Wkrotce", 120, 85, &fonts::Font4);
  canvas.setTextDatum(bottom_center);
  canvas.setTextColor(COL_DIM);
  canvas.drawString("A lub B: powrot do menu", 120, 134, &fonts::Font2);
}

// Ekran przed startem serii: "zdejmij sztange" / "ustaw sie" (pasek
// postepu spokoju) / "GOTOWE" (zielony, do pierwszego powtorzenia).
// Zwraca true, gdy narysowal (wtedy zwyklego ekranu LIFT nie rysujemy).
bool drawSetStart() {
  using RD = liftup::RepDetector;
  if (reps.setState == RD::ARMED && reps.repTotal > 0) return false;
  char buf[32];
  canvas.setTextDatum(middle_center);
  if (reps.setState == RD::ARMED) {
    canvas.fillRect(0, 21, canvas.width(), canvas.height() - 21, COL_GREEN);
    canvas.setTextColor(COL_BG);
    canvas.drawString("GOTOWE", 120, 62, &fonts::Font4);
    canvas.drawString("zaczynaj powtorzenia", 120, 98, &fonts::Font2);
  } else if (reps.setState == RD::WAIT_MOVE) {
    canvas.setTextColor(COL_AMBER);
    canvas.drawString("ZDEJMIJ SZTANGE", 120, 50, &fonts::Font4);
    canvas.setTextColor(COL_TEXT);
    snprintf(buf, sizeof(buf), "potem stoj spokojnie %.0f s", reps.holdS);
    canvas.drawString(buf, 120, 84, &fonts::Font2);
    canvas.setTextColor(COL_DIM);
    canvas.drawString("B 1s: start z dolu", 120, 116, &fonts::Font2);
  } else {
    canvas.setTextColor(COL_AMBER);
    canvas.drawString("USTAW SIE", 120, 46, &fonts::Font4);
    float left = reps.holdS - reps.calmTime;
    if (left < 0) left = 0;
    canvas.setTextColor(COL_TEXT);
    snprintf(buf, sizeof(buf), "stoj spokojnie: %.1f s", left);
    canvas.drawString(buf, 120, 78, &fonts::Font2);
    int w = (int)(200 * reps.calmTime / reps.holdS);
    if (w > 200) w = 200;
    canvas.drawRoundRect(20, 96, 200, 14, 4, COL_DIM);
    if (w > 0) canvas.fillRoundRect(20, 96, w, 14, 4, COL_GREEN);
    canvas.setTextColor(COL_DIM);
    canvas.drawString(reps.startFromTop ? "start z gory (B 1s: zmien)" : "start z dolu (B 1s: zmien)",
                      120, 124, &fonts::Font2);
  }
  canvas.setTextDatum(top_left);
  return true;
}

void drawLift() {
  const char *title = reps.startFromTop ? (reps.inSegment ? "LIFT gora  * ruch" : "LIFT gora")
                                        : (reps.inSegment ? "LIFT dol  * ruch" : "LIFT dol");
  drawTopBar(title);
  if (drawSetStart()) return;

  // Lewa strona: srednia predkosc ostatniego powtorzenia (duze cyfry)
  char buf[24];
  canvas.setTextDatum(top_left);
  if (hasRep) {
    snprintf(buf, sizeof(buf), "%.2f", lastRep.meanVel);
    canvas.setTextColor(zoneColor(lastRep.meanVel));
  } else {
    snprintf(buf, sizeof(buf), "-.--");
    canvas.setTextColor(COL_DIM);
  }
  canvas.drawString(buf, 4, 24, &fonts::Font7);       // cyfry 7-segmentowe, 48 px
  canvas.setTextColor(COL_DIM);
  canvas.drawString("m/s srednia", 6, 76, &fonts::Font2);

  // Prawa strona: powtorzenia, szczyt, zakres, spadek
  int x = 150;
  canvas.drawString("POWT", x, 22, &fonts::Font2);
  canvas.setTextColor(COL_TEXT);
  snprintf(buf, sizeof(buf), "%u", reps.repTotal);
  canvas.drawString(buf, x + 40, 20, &fonts::Font4);

  canvas.setTextColor(COL_DIM);
  if (hasRep) {
    // tempo: faza w dol - pauza - faza w gore [s]
    if (lastRep.eccS > 0)
      snprintf(buf, sizeof(buf), "%.1f-%.1f-%.1f", lastRep.eccS, lastRep.pauseS, lastRep.duration);
    else
      snprintf(buf, sizeof(buf), "w gore %.1f s", lastRep.duration);
    canvas.drawString(buf, x, 46, &fonts::Font2);
    snprintf(buf, sizeof(buf), "ROM %.0f cm", lastRep.rom * 100);
    canvas.drawString(buf, x, 62, &fonts::Font2);
    // spadek predkosci wzgledem najlepszego powtorzenia w serii
    float loss = bestVel > 0 ? (1.0f - lastRep.meanVel / bestVel) * 100.0f : 0;
    snprintf(buf, sizeof(buf), "spadek %.0f%%", loss);
    canvas.setTextColor(loss >= 20 ? COL_RED : COL_DIM);
    canvas.drawString(buf, x, 78, &fonts::Font2);
  } else {
    canvas.drawString("A: nowa seria", x, 46, &fonts::Font2);
    canvas.drawString("A 1s: kalibr.", x, 62, &fonts::Font2);
    canvas.drawString("B: menu", x, 78, &fonts::Font2);
  }

  // Dol: slupki powtorzen (wyzszy = szybciej, skala do 1.4 m/s)
  const int top = 97, bottom = 134;
  canvas.drawFastHLine(0, bottom, canvas.width(), COL_LINE);
  int w = canvas.width() / MAX_BARS;
  for (int i = 0; i < setVelCount; i++) {
    float v = setVel[i];
    int h = (int)((v / 1.4f) * (bottom - top));
    if (h > bottom - top) h = bottom - top;
    if (h < 2) h = 2;
    canvas.fillRect(i * w + 2, bottom - h, w - 4, h, zoneColor(v));
  }
}

void drawJump() {
  drawTopBar(jumps.state != 0 ? (jumps.onBelt ? "JUMP pas  * lot" : "JUMP kostka  * lot")
                              : (jumps.onBelt ? "JUMP pas" : "JUMP kostka"));
  const liftup::Jump &j = jumps.last;
  char buf[24];
  canvas.setTextDatum(top_left);
  if (hasJump) {
    snprintf(buf, sizeof(buf), "%.1f", j.heightM * 100);
    canvas.setTextColor(COL_GREEN);
  } else {
    snprintf(buf, sizeof(buf), "--.-");
    canvas.setTextColor(COL_DIM);
  }
  canvas.drawString(buf, 4, 24, &fonts::Font7);
  canvas.setTextColor(COL_DIM);
  canvas.drawString("cm wysokosc", 6, 76, &fonts::Font2);

  int x = 150;
  canvas.drawString("SKOKI", x, 22, &fonts::Font2);
  canvas.setTextColor(COL_TEXT);
  snprintf(buf, sizeof(buf), "%u", jumps.jumpTotal);
  canvas.drawString(buf, x + 46, 20, &fonts::Font4);
  canvas.setTextColor(COL_DIM);
  bool showReject = shownRejects > 0 && millis() - rejectShownMs < 5000;
  if (showReject) {
    // ostatni odrzucony skok: powod, czas lotu, ile procent lotu bylo "niewazkie"
    canvas.setTextColor(COL_RED);
    snprintf(buf, sizeof(buf), "X %s", rejectText(jumps.lastReject));
    canvas.drawString(buf, x, 46, &fonts::Font2);
    snprintf(buf, sizeof(buf), "%.0fms %.0f%%", jumps.rejectFlightS * 1000, jumps.rejectLowPct);
    canvas.drawString(buf, x, 62, &fonts::Font2);
    canvas.setTextColor(COL_DIM);
  } else if (hasJump) {
    // druga metoda dla porownania
    if (jumps.onBelt && j.hTakeoffM > 0)
      snprintf(buf, sizeof(buf), "z lotu %.1f", j.hFlightM * 100);
    else if (jumps.onBelt)
      snprintf(buf, sizeof(buf), "z lotu (stoj 1s!)");
    else
      snprintf(buf, sizeof(buf), "lot %.0f ms", j.flightS * 1000);
    canvas.drawString(buf, x, 46, &fonts::Font2);
    snprintf(buf, sizeof(buf), "max %.1f cm", bestJump);
    canvas.drawString(buf, x, 62, &fonts::Font2);
  } else {
    canvas.drawString(jumps.onBelt ? "Stoj 1 s, skacz" : "Skacz!", x, 46, &fonts::Font2);
    canvas.drawString("A: nowa seria", x, 62, &fonts::Font2);
    canvas.drawString("B 1s: pas/kostka", x, 78, &fonts::Font2);
  }

  // slupki skokow (skala: najlepszy skok albo min. 60 cm)
  const int top = 97, bottom = 134;
  float scale = bestJump > 60 ? bestJump : 60;
  canvas.drawFastHLine(0, bottom, canvas.width(), COL_LINE);
  int w = canvas.width() / MAX_BARS;
  for (int i = 0; i < setJumpCount; i++) {
    int h = (int)(setJump[i] / scale * (bottom - top));
    if (h < 2) h = 2;
    canvas.fillRect(i * w + 2, bottom - h, w - 4, h,
                    setJump[i] >= bestJump * 0.95f ? COL_GREEN : COL_BLUE);
  }
}

void updateScreen() {
  unsigned long ms = millis();

  // bateria co 10 s, nie w trakcie ruchu (odczyt idzie przez I2C)
  if (!reps.inSegment && jumps.state == 0 && (lastBatteryMs == 0 || ms - lastBatteryMs > 10000)) {
    lastBatteryMs = ms;
    int p = M5.Power.getBatteryLevel();
    if (p != batteryPct) { batteryPct = p; screenDirty = true; }
  }
  static bool rejectVisible = false;
  bool rv = shownRejects > 0 && ms - rejectShownMs < 5000;
  if (rv != rejectVisible) { rejectVisible = rv; screenDirty = true; }
  static bool lastBle = false;
  if (lastBle != bleConnected) { lastBle = bleConnected; screenDirty = true; }

  // nowa klatka: rysujemy w pamieci, max 5x na sekunde
  if (bandY < 0 && screenDirty && ms - lastDrawMs >= 200) {
    screenDirty = false;
    lastDrawMs = ms;
    canvas.fillScreen(COL_BG);
    if (screen == SCR_HOME) drawHome();
    else if (screen == SCR_POWEROFF) drawPowerOff();
    else if (screen == SCR_MENU) drawMenu();
    else if (screen == SCR_LIFT) drawLift();
    else if (screen == SCR_JUMP) drawJump();
    else drawSoon();
    bandY = 0;
  }
  // wysylanie na wyswietlacz po jednym pasku
  if (bandY >= 0) {
    int h = BAND_H;
    if (bandY + h > canvas.height()) h = canvas.height() - bandY;
    M5.Display.setClipRect(0, bandY, canvas.width(), h);
    canvas.pushSprite(0, 0);
    M5.Display.clearClipRect();
    bandY += h;
    if (bandY >= canvas.height()) bandY = -1;
  }
}

// ---------------------------------------------------------------------------
// USB: podglad i komendy
// ---------------------------------------------------------------------------
void debugOutput() {
  if (!Serial || mode != MODE_DEBUG) return;
  if (screen != SCR_LIFT && screen != SCR_JUMP) return;
  unsigned long ms = millis();
  if (ms - lastDebugMs < 100) return;
  float hz = samplesSinceDebug * 1000.0f / (ms - lastDebugMs);
  lastDebugMs = ms;
  samplesSinceDebug = 0;

  char line[160];
  if (screen == SCR_JUMP) {
    snprintf(line, sizeof(line), "|a|: %.2f g | %s | skoki: %u | %3.0f Hz\n", lastAccNorm,
             jumps.state == 0 ? "ziemia" : (jumps.state == 1 ? "lot   " : "ladow."),
             jumps.jumpTotal, hz);
    Serial.print(line);
    return;
  }
  snprintf(line, sizeof(line),
           "przechyl: %5.1f st | a_pion: %+.3f g | v: %+.2f m/s | max v: %+.2f | %s | seria: %s %.1f s | %3.0f Hz\n",
           fusion.tiltDeg(), lastAVert, reps.liveV, peakLiveV,
           reps.inSegment ? "ruch " : (reps.quiet ? "cisza" : "czeka"),
           reps.setState == liftup::RepDetector::ARMED ? "GO   "
               : (reps.setState == liftup::RepDetector::WAIT_MOVE ? "zdejm" : "ustaw"),
           reps.calmTime, hz);
  Serial.print(line);
  peakLiveV = 0;
}

void readSerialCommand() {
  while (Serial.available()) {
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

// Wysyla cale nagranie z pamieci przez USB jako CSV (od najstarszej probki).
void dumpRecording() {
  bool wasEnabled = rec.enabled;
  rec.enabled = false;   // nie dopisujemy w trakcie wysylania
  Serial.print("# DUMP start | firmware "); Serial.print(FW_VERSION);
  Serial.print(" | probek: "); Serial.println(rec.count);
  Serial.println("dt_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,flags");
  char line[96];
  for (uint32_t i = 0; i < rec.count; i++) {
    const liftup::RecSample &r = rec.at(i);
    snprintf(line, sizeof(line), "%.2f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%u\n", r.dt10us * 0.01f,
             r.a[0] / 4096.0f, r.a[1] / 4096.0f, r.a[2] / 4096.0f,
             r.g[0] / 16.0f, r.g[1] / 16.0f, r.g[2] / 16.0f, r.flags);
    Serial.print(line);
    if ((i & 1023) == 0) delay(1);   // oddech dla USB i watkow systemu
  }
  Serial.println("# DUMP end");
  rec.enabled = wasEnabled;
  lastSampleUs = micros();
  reps.abortSegment();
  rec.event(liftup::REC_EV_GAP);
}

void handleCommand(const char *cmd) {
  if (strcmp(cmd, "RAW") == 0) {
    mode = MODE_RAW;
    Serial.println("# RAW start");
    startUs = micros();
    if (screen == SCR_JUMP)
      Serial.println("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,a_norm_g,stan_skoku");
    else
      Serial.println("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,a_pion_g,v_ms,bezruch,cisza");
  } else if (strcmp(cmd, "DEBUG") == 0) {
    mode = MODE_DEBUG;
    Serial.println("# DEBUG (podglad dziala w trybie LIFT i JUMP)");
  } else if (strcmp(cmd, "STOP") == 0) {
    mode = MODE_QUIET;
    Serial.println("# STOP");
  } else if (strcmp(cmd, "RESET") == 0) {
    newSet();
  } else if (strcmp(cmd, "MODE") == 0) {
    sendMode();
    sendSettings();
  } else if (strcmp(cmd, "LIFT") == 0) {
    if (screen != SCR_LIFT) { goLift(); sendMode(); }
  } else if (strcmp(cmd, "JUMP") == 0) {
    if (screen != SCR_JUMP) { goJump(); sendMode(); }
  } else if (strcmp(cmd, "START:GORA") == 0) {
    if (!reps.startFromTop) setStartFromTop(true); else sendSettings();
  } else if (strcmp(cmd, "START:DOL") == 0) {
    if (reps.startFromTop) setStartFromTop(false); else sendSettings();
  } else if (strncmp(cmd, "HOLD:", 5) == 0) {
    float h = atof(cmd + 5);
    if (h >= 0.5f && h <= 10.0f) {
      reps.holdS = h;
      prefs.putFloat("holdS", h);
    }
    sendSettings();
  } else if (strcmp(cmd, "PAS") == 0) {
    setOnBelt(true);
  } else if (strcmp(cmd, "KOSTKA") == 0) {
    setOnBelt(false);
  } else if (strcmp(cmd, "DUMP") == 0) {
    dumpRecording();
  } else if (strcmp(cmd, "RECCLR") == 0) {
    rec.clear();
    Serial.println("# nagranie wyczyszczone");
  } else if (strcmp(cmd, "CAL") == 0) {
    calibrate();
  } else if (strcmp(cmd, "INFO") == 0) {
    Serial.print("# firmware "); Serial.println(FW_VERSION);
    float el = (micros() - rateStartUs) * 1e-6f;
    Serial.print("# srednia czestotliwosc [Hz]: "); Serial.println(el > 0 ? rateSamples / el : 0, 1);
    rateStartUs = micros();
    rateSamples = 0;
    Serial.print("# przerwy > 50 ms: "); Serial.println((float)longGaps, 0);
    Serial.print("# blad pionu (bias) [g]: "); Serial.println(reps.aBias, 4);
    Serial.print("# bateria [%]: "); Serial.println(batteryPct);
    Serial.print("# start serii: "); Serial.println(reps.startFromTop ? "z gory" : "z dolu");
    Serial.print("# spokoj przed startem [s]: "); Serial.println(reps.holdS, 1);
    Serial.print("# odrzucone ruchy w gore bez zejscia: "); Serial.println(reps.noEccRejects);
    Serial.print("# JUMP: urzadzenie na "); Serial.println(jumps.onBelt ? "pasie" : "kostce");
    Serial.print("# nagranie w pamieci [s]: "); Serial.print(rec.seconds(), 0);
    Serial.print(" z max "); Serial.print(rec.capacity * 0.005f, 0);
    Serial.println(rec.inPsram ? " (PSRAM)" : " (zwykla pamiec - krotko)");
  } else {
    Serial.print("# Nieznana komenda: ");
    Serial.println(cmd);
  }
}
