// Modul MX RATSTER: stick jako myszka Bluetooth, ktora co jakis czas
// lekko rusza kursorem (o 1-2 piksele tam i z powrotem), zeby komputer
// nie uznal, ze nikogo nie ma (status w Teams zostaje zielony).
//
// Jak dziala:
//  - Wybranie modulu w MODULY zapisuje "uruchom MX RATSTER" i restartuje
//    stick. Po restarcie Bluetooth startuje od razu jako myszka (HID)
//    o nazwie "MX Ratster" - bez serwisu LIFT UP. Dzieki restartowi oba
//    tryby Bluetooth sie nie mieszaja.
//  - W tym trybie stick ma INNY adres Bluetooth niz w LIFT UP, wiec
//    komputer, ktory sparowal myszke, nie probuje lapac sticka na silowni
//    (i telefon z aplikacja LIFT UP dalej laczy sie normalnie).
//  - Wyjscie (B) zapisuje "normalny start" i restartuje stick -> MODULY.
//    Wylaczenie i wlaczenie sticka tez wraca do MODULY.
//
// Przyciski: A = ON / OFF (zapamietywane), B = wyjscie do MODULY.
#pragma once
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <esp_mac.h>
#include "ratster_draw.h"

// Ruchy kursora: co ile sekund (losowo z tego zakresu). Teams zmienia
// status na "z dala" po ok. 5 min bez ruchu, wiec 30-60 s to duzy zapas.
const int RAT_MIN_S = 30;
const int RAT_MAX_S = 60;
const int RAT_STEP_PX = 2;        // o ile pikseli w bok (i z powrotem)

namespace ratster {

BLEHIDDevice *hid = nullptr;
BLECharacteristic *mouseIn = nullptr;
volatile bool connected = false;
volatile bool restartAdv = false;
bool on = true;
unsigned long moves = 0;
unsigned long nextMoveMs = 0;     // kiedy nastepny ruch
unsigned long backMs = 0;         // kiedy cofnac kursor (0 = nic)
int backDx = 0;
unsigned long lastFrameMs = 0;
unsigned long lastBatMs = 0;
int battery = -1;

// Opis myszki dla komputera (standardowa mysz: 3 przyciski, X, Y, kolko).
// Raport ma 4 bajty: przyciski, X, Y, kolko.
const uint8_t REPORT_MAP[] = {
  0x05, 0x01,  // Usage Page (Generic Desktop)
  0x09, 0x02,  // Usage (Mouse)
  0xA1, 0x01,  // Collection (Application)
  0x85, 0x01,  //   Report ID (1)
  0x09, 0x01,  //   Usage (Pointer)
  0xA1, 0x00,  //   Collection (Physical)
  0x05, 0x09,  //     Usage Page (Buttons)
  0x19, 0x01, 0x29, 0x03,        // Usage Min 1, Max 3
  0x15, 0x00, 0x25, 0x01,        // Logical Min 0, Max 1
  0x95, 0x03, 0x75, 0x01,        // 3 x 1 bit
  0x81, 0x02,                    // Input (Data, Var, Abs)
  0x95, 0x01, 0x75, 0x05,        // 1 x 5 bitow wypelnienia
  0x81, 0x03,                    // Input (Const)
  0x05, 0x01,                    // Usage Page (Generic Desktop)
  0x09, 0x30, 0x09, 0x31, 0x09, 0x38,  // X, Y, Wheel
  0x15, 0x81, 0x25, 0x7F,        // -127..127
  0x75, 0x08, 0x95, 0x03,        // 3 x 8 bitow
  0x81, 0x06,                    // Input (Data, Var, Rel)
  0xC0,        //   End Collection
  0xC0         // End Collection
};

// Diagnostyka startu: kazdy krok jest zapisywany w pamieci. Jesli stick
// sie zawiesi i uruchomi od nowa, ekran MODULY pokaze, na ktorym kroku.
const char *STEP_NAMES[] = {"", "adres BT", "start Bluetooth", "myszka HID",
                            "parowanie", "rozglaszanie", "", "", "", "", "ekran"};
void step(uint8_t n) {
  prefs.putUChar("ratStep", n);
  Serial.printf("MX RATSTER krok %u: %s\n", n, n <= 10 ? STEP_NAMES[n] : "");
  if (n >= 1 && n <= 5) {
    M5.Display.fillScreen(BG);
    M5.Display.setTextDatum(middle_center);
    M5.Display.setTextColor(PINK, BG);
    M5.Display.drawString("MX RATSTER", 120, 45, &fonts::Font4);
    M5.Display.setTextColor(DIM, BG);
    char t[40];
    snprintf(t, sizeof(t), "start %u/5: %s", n, STEP_NAMES[n]);
    M5.Display.drawString(t, 120, 85, &fonts::Font2);
  }
  Serial.flush();
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *) override { connected = true; }
  void onDisconnect(BLEServer *) override {
    connected = false;
    restartAdv = true;
  }
};

void sendMove(int dx, int dy) {
  if (!connected || !mouseIn) return;
  uint8_t r[4] = {0, (uint8_t)(int8_t)dx, (uint8_t)(int8_t)dy, 0};
  mouseIn->setValue(r, sizeof(r));
  mouseIn->notify();
}

void scheduleNext() {
  nextMoveMs = millis() + 1000UL * (unsigned long)random(RAT_MIN_S, RAT_MAX_S + 1);
}

// Inny adres Bluetooth niz w LIFT UP: zmieniamy ostatni bajt adresu
// bazowego (musi byc ustawione PRZED startem Bluetooth).
void useOwnAddress() {
  uint8_t mac[6];
  if (esp_efuse_mac_get_default(mac) == ESP_OK) {
    mac[5] ^= 0x5A;
    esp_base_mac_addr_set(mac);
  }
}

void setupHid() {
  step(1);
  // Gdy poprzedni start padl zaraz po zmianie adresu - tym razem bez niej.
  if (prefs.getBool("ratNoMac", false)) Serial.println("MX RATSTER: bez zmiany adresu BT");
  else useOwnAddress();
  step(2);
  BLEDevice::init("MX Ratster");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());

  step(3);
  hid = new BLEHIDDevice(server);
  mouseIn = hid->inputReport(1);
  // manufacturer() bez argumentu najpierw TWORZY pole "producent";
  // samo manufacturer("...") wpisywalo do nieistniejacego pola -> restart.
  hid->manufacturer()->setValue("Ratster");
  hid->pnp(0x02, 0x02E5, 0x0001, 0x0100);   // 0x02E5 = Espressif (producent chipu)
  hid->hidInfo(0x00, 0x01);
  hid->reportMap((uint8_t *)REPORT_MAP, sizeof(REPORT_MAP));
  hid->startServices();
  hid->setBatteryLevel(100);

  step(4);
  // Parowanie bez kodu PIN (jak zwykla myszka), z zapamietaniem.
  BLESecurity *sec = new BLESecurity();
  sec->setAuthenticationMode(ESP_LE_AUTH_REQ_SC_BOND);
  sec->setCapability(ESP_IO_CAP_NONE);

  step(5);
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->setAppearance(0x03C2);   // ikonka myszki na komputerze
  adv->addServiceUUID(hid->hidService()->getUUID());
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void exitModule() {
  prefs.putUChar("boot", 0);
  M5.Speaker.tone(800, 80);
  M5.Display.fillScreen(BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(PINK, BG);
  M5.Display.drawString("Wracam do MODULY...", 120, 67, &fonts::Font2);
  delay(400);
  esp_restart();
}

}  // namespace ratster

// Wywolywane przy zwyklym starcie: jesli poprzedni start MX RATSTER sie
// nie udal, pokaz na ktorym kroku (zeby wiedziec, co naprawiac).
void ratsterReportFailure() {
  uint8_t n = prefs.getUChar("ratStep", 0);
  if (n == 0) return;
  prefs.putUChar("ratStep", 0);
  if (n == 2) prefs.putBool("ratNoMac", true);   // nastepnym razem bez zmiany adresu
  Serial.printf("MX RATSTER: poprzedni start przerwany na kroku %u\n", n);
  M5.Display.fillScreen(COL_BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(COL_AMBER, COL_BG);
  M5.Display.drawString("MX RATSTER: blad", 120, 35, &fonts::Font4);
  M5.Display.setTextColor(COL_TEXT, COL_BG);
  char t[40];
  snprintf(t, sizeof(t), "krok %u: %s", n, n <= 10 ? ratster::STEP_NAMES[n] : "restart");
  M5.Display.drawString(t, 120, 70, &fonts::Font4);
  M5.Display.setTextColor(COL_DIM, COL_BG);
  M5.Display.drawString("zrob zdjecie i wyslij Claude", 120, 105, &fonts::Font2);
  M5.Speaker.tone(500, 200);
  unsigned long t0 = millis();
  while (millis() - t0 < 8000) {     // 8 s albo do nacisniecia przycisku
    M5.update();
    if (M5.BtnA.wasClicked() || M5.BtnB.wasClicked()) break;
    delay(10);
  }
}

// Wybor modulu w MODULY: zapamietaj i uruchom stick od nowa jako myszke.
void openRatster() {
  prefs.putUChar("boot", 1);
  prefs.putUChar("ratStep", 99);   // 99 = restart (nadpisze go start modulu)
  M5.Display.fillScreen(COL_BG);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(COL_PINK, COL_BG);
  M5.Display.drawString("MX RATSTER", 120, 52, &fonts::Font4);
  M5.Display.setTextColor(COL_DIM, COL_BG);
  M5.Display.drawString("uruchamiam...", 120, 86, &fonts::Font2);
  delay(500);
  esp_restart();
}

// Start sticka w trybie MX RATSTER (wywolywane z setup()).
void ratsterSetup() {
  using namespace ratster;
  prefs.putUChar("boot", 0);   // nastepne wlaczenie = zwykle MODULY
  on = prefs.getBool("ratOn", true);
  M5.Display.setBrightness(50);   // ciemniej = dluzej na baterii
  M5.BtnA.setHoldThresh(1000);
  M5.BtnB.setHoldThresh(1000);
  randomSeed(esp_random());
  setupHid();
  step(10);   // Bluetooth gotowy, teraz pierwszy ekran
  scheduleNext();
  Serial.println("MX RATSTER: Bluetooth jako myszka 'MX Ratster'.");
}

void ratsterLoop() {
  using namespace ratster;
  M5.update();
  unsigned long ms = millis();

  if (M5.BtnA.wasClicked()) {
    on = !on;
    prefs.putBool("ratOn", on);
    M5.Speaker.tone(on ? 1600 : 900, 60);
    scheduleNext();
  }
  if (M5.BtnB.wasClicked()) exitModule();

  if (restartAdv) {
    restartAdv = false;
    delay(100);
    BLEDevice::startAdvertising();
  }

  // ruch kursora: w bok, a po chwili z powrotem (kursor zostaje w miejscu)
  if (on && connected && backMs == 0 && (long)(ms - nextMoveMs) >= 0) {
    backDx = (random(2) ? 1 : -1) * RAT_STEP_PX;
    sendMove(backDx, 0);
    backMs = ms + 150;
    moves++;
  }
  if (backMs && (long)(ms - backMs) >= 0) {
    sendMove(-backDx, 0);
    backMs = 0;
    scheduleNext();
  }

  // bateria co 30 s (tez dla komputera: poziom baterii myszki)
  if (lastBatMs == 0 || ms - lastBatMs > 30000) {
    lastBatMs = ms;
    battery = M5.Power.getBatteryLevel();
    if (hid && battery >= 0 && battery <= 100) hid->setBatteryLevel(battery);
  }

  // ekran 8 razy na sekunde (animacja szczura)
  if (ms - lastFrameMs >= 125) {
    lastFrameMs = ms;
    View v;
    v.on = on;
    v.connected = connected;
    v.battery = battery;
    v.moves = moves;
    v.nextS = (on && connected && backMs == 0) ? (int)((long)(nextMoveMs - ms) / 1000) : -1;
    if (v.nextS < 0 && on && connected) v.nextS = 0;
    v.ms = ms;
    drawScreen(canvas, v);
    canvas.pushSprite(0, 0);
    static bool firstFrame = true;
    if (firstFrame) {          // start udany - kasujemy diagnostyke
      firstFrame = false;
      ratster::step(0);
    }
  }
  delay(5);
}
