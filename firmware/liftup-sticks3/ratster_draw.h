// Modul MX RATSTER - rysowanie ekranu (szczur w garniturze).
//
// Tylko rysowanie: bez Bluetooth i bez przyciskow, wiec ten sam kod mozna
// narysowac na komputerze (tools/test/preview_ratster.cpp) i obejrzec
// jako obrazek przed wgraniem.
//
// Ekran 240 x 135: po lewej scenka (szczur przy klawiaturze: pisze, gdy
// modul jest wlaczony, spi, gdy wylaczony), po prawej ON / OFF i status.
#pragma once
#include <cstdint>
#include <cstdio>

namespace ratster {

// Co pokazac na ekranie (wypelnia firmware)
struct View {
  bool on;              // ON = rusza kursorem
  bool connected;       // komputer polaczony przez Bluetooth
  int battery;          // % baterii, -1 = nie wiadomo
  unsigned long moves;  // ile razy poruszyl kursorem od wlaczenia
  int nextS;            // za ile sekund nastepny ruch (-1 = nie dotyczy)
  uint32_t ms;          // czas (do animacji)
};

// Kolory (RGB565). Tlo i roz jak flagIQ.lab.
const uint16_t BG = 0x0862;       // #0E0E12
const uint16_t CARD = 0x18C4;     // #1A1A22
const uint16_t LINE = 0x2946;     // #2A2A35
const uint16_t PINK = 0xF8F1;     // #FF1F8E
const uint16_t PINK_L = 0xFB78;   // #FF6EC7
const uint16_t WHITE = 0xFFFF;
const uint16_t DIM = 0x8C53;      // #8A8A99
const uint16_t GREEN = 0x07E0;
const uint16_t AMBER = 0xFD20;
const uint16_t FUR = 0x9CF3;      // #9C9C9C szare futro
const uint16_t FUR_L = 0xC618;    // #C0C0C0 jasny pyszczek
const uint16_t FUR_D = 0x6B4D;    // #6B6B6B cien
const uint16_t SKIN = 0xFD37;     // #F8A4B8 uszy, lapki, ogon
const uint16_t NAVY = 0x2109;     // #20224A garnitur
const uint16_t NAVY_D = 0x1086;   // #101030 klapy marynarki
const uint16_t KEYB = 0x39E7;     // #3C3C3C klawiatura
const uint16_t KEY = 0x6B4D;      // klawisze
const uint16_t BLACK = 0x0000;

// Szczur w garniturze przy klawiaturze. cx = srodek szczura.
template <class C>
void drawRat(C &cv, int cx, bool working, uint32_t ms) {
  const int deskY = 104;
  // Pisze: 4 klatki na sekunde, lapki na zmiane. Spi: glowa nizej.
  int frame = (ms / 125) % 4;
  int headDy = working ? ((frame == 1 || frame == 3) ? 1 : 0) : 5;
  bool leftDown = working ? (frame == 0 || frame == 1) : true;
  bool rightDown = working ? (frame == 2 || frame == 3) : true;
  bool blink = working && (ms % 4000) < 150;

  // ogon (wystaje zza marynarki po lewej, koniec macha przy pisaniu)
  int tw = working ? ((ms / 250) % 2) * 3 : 0;
  cv.drawWideLine(cx - 22, deskY - 6, cx - 38, deskY - 8, 2, SKIN);
  cv.drawWideLine(cx - 38, deskY - 8, cx - 46, deskY - 18, 2, SKIN);
  cv.drawWideLine(cx - 46, deskY - 18, cx - 42 + tw, deskY - 28, 1, SKIN);

  // tulow: marynarka, koszula, krawat
  cv.fillRoundRect(cx - 26, 70, 52, 42, 12, NAVY);
  cv.fillTriangle(cx - 8, 70, cx + 8, 70, cx, 90, WHITE);
  cv.fillTriangle(cx - 12, 70, cx - 7, 70, cx - 2, 90, NAVY_D);   // klapy
  cv.fillTriangle(cx + 12, 70, cx + 7, 70, cx + 2, 90, NAVY_D);
  cv.fillTriangle(cx - 3, 71, cx + 3, 71, cx, 75, PINK);           // wezel
  cv.fillTriangle(cx, 74, cx + 4, 84, cx - 4, 84, PINK);           // krawat
  cv.fillTriangle(cx + 4, 84, cx - 4, 84, cx, 91, PINK);

  // glowa: uszy, glowa, pyszczek
  int hy = 50 + headDy;
  cv.fillCircle(cx - 19, hy - 15, 11, FUR);
  cv.fillCircle(cx + 19, hy - 15, 11, FUR);
  cv.fillCircle(cx - 19, hy - 15, 7, SKIN);
  cv.fillCircle(cx + 19, hy - 15, 7, SKIN);
  cv.fillEllipse(cx, hy, 22, 19, FUR);
  cv.fillEllipse(cx, hy + 10, 12, 9, FUR_L);
  cv.fillEllipse(cx, hy + 6, 4, 3, PINK);                          // nos
  cv.fillRect(cx - 3, hy + 12, 2, 4, WHITE);                       // zeby
  cv.fillRect(cx + 1, hy + 12, 2, 4, WHITE);
  // wasy
  cv.drawLine(cx - 10, hy + 8, cx - 28, hy + 4, FUR_D);
  cv.drawLine(cx - 10, hy + 10, cx - 28, hy + 12, FUR_D);
  cv.drawLine(cx + 10, hy + 8, cx + 28, hy + 4, FUR_D);
  cv.drawLine(cx + 10, hy + 10, cx + 28, hy + 12, FUR_D);
  // oczy
  if (working && !blink) {
    cv.fillCircle(cx - 9, hy - 3, 4, BLACK);
    cv.fillCircle(cx + 9, hy - 3, 4, BLACK);
    cv.fillCircle(cx - 8, hy - 5, 1, WHITE);
    cv.fillCircle(cx + 10, hy - 5, 1, WHITE);
  } else {
    // zamkniete oczy: luki
    cv.fillArc(cx - 9, hy - 4, 3, 5, 20, 160, BLACK);
    cv.fillArc(cx + 9, hy - 4, 3, 5, 20, 160, BLACK);
  }

  // biurko i klawiatura
  cv.fillRect(0, deskY, 140, 14, CARD);
  cv.drawFastHLine(0, deskY, 140, LINE);
  cv.fillRoundRect(cx - 32, deskY - 9, 64, 12, 3, KEYB);
  int pressed = working ? (ms / 125) % 16 : -1;   // klawisz "wcisniety" teraz
  for (int r = 0; r < 2; r++) {
    for (int k = 0; k < 8; k++) {
      uint16_t c = (r * 8 + k == pressed) ? PINK : KEY;
      cv.fillRect(cx - 29 + k * 7, deskY - 7 + r * 5, 5, 3, c);
    }
  }

  // rece: rekawy od ramion do lapek
  int lpY = deskY - (leftDown ? 6 : 11);
  int rpY = deskY - (rightDown ? 6 : 11);
  cv.drawWideLine(cx - 22, 78, cx - 16, lpY - 2, 5, NAVY);
  cv.drawWideLine(cx + 22, 78, cx + 16, rpY - 2, 5, NAVY);
  cv.fillEllipse(cx - 16, lpY, 6, 3, SKIN);
  cv.fillEllipse(cx + 16, rpY, 6, 3, SKIN);

  // kubek kawy (roz flagIQ.lab)
  int mx = cx + 46;
  cv.fillRoundRect(mx, deskY - 13, 13, 13, 2, PINK);
  cv.fillCircle(mx + 13, deskY - 7, 4, PINK);                      // ucho
  cv.fillCircle(mx + 13, deskY - 7, 2, BG);
  if (working) {
    int s = (ms / 250) % 3;                                         // para
    cv.drawLine(mx + 4, deskY - 16 - s, mx + 2, deskY - 21 - s, DIM);
    cv.drawLine(mx + 9, deskY - 17 + s - 2, mx + 11, deskY - 22 + s - 2, DIM);
  }

  cv.setTextColor(PINK_L);
  if (working) {
    // "klik" co jakis czas nad klawiatura
    if ((ms / 500) % 3 == 0) {
      cv.setTextDatum(middle_center);
      cv.drawString("klik", leftDown ? cx - 38 : cx + 36, 64, &fonts::Font2);
    }
  } else {
    // Z z z unosza sie nad glowa
    cv.setTextDatum(middle_center);
    for (int i = 0; i < 3; i++) {
      int ph = (int)((ms / 120 + i * 9) % 27);   // 0..26
      cv.drawString(i == 1 ? "Z" : "z", cx + 26 + ph / 2, 44 - ph, &fonts::Font2);
    }
  }
}

template <class C>
void drawScreen(C &cv, const View &v) {
  cv.fillScreen(BG);

  // gorny pasek: nazwa, Bluetooth, bateria
  cv.setTextDatum(top_left);
  cv.setTextColor(DIM);
  cv.drawString("MX RATSTER", 4, 2, &fonts::Font2);
  cv.setTextDatum(top_right);
  cv.setTextColor(v.connected ? GREEN : DIM);
  cv.drawString(v.connected ? "BT ok" : "BT --", 190, 2, &fonts::Font2);
  char b[8];
  if (v.battery >= 0) snprintf(b, sizeof(b), "%d%%", v.battery);
  else snprintf(b, sizeof(b), "--%%");
  cv.setTextColor(v.battery >= 0 && v.battery < 20 ? AMBER : DIM);
  cv.drawString(b, 236, 2, &fonts::Font2);
  cv.drawFastHLine(0, 19, 240, LINE);

  // scenka: pracuje tylko gdy ON i polaczony z komputerem
  bool working = v.on && v.connected;
  drawRat(cv, 58, working, v.ms);

  // prawa strona: ON / OFF
  const int px = 146, pw = 90;
  if (v.on) {
    cv.fillRoundRect(px, 26, pw, 30, 15, PINK);
    cv.setTextColor(WHITE);
  } else {
    cv.fillRoundRect(px, 26, pw, 30, 15, CARD);
    cv.drawRoundRect(px, 26, pw, 30, 15, LINE);
    cv.setTextColor(DIM);
  }
  cv.setTextDatum(middle_center);
  cv.drawString(v.on ? "ON" : "OFF", px + pw / 2, 42, &fonts::Font4);

  // status pod spodem
  char l1[20], l2[20];
  uint16_t c1 = WHITE;
  if (!v.connected) {
    snprintf(l1, sizeof(l1), "sparuj w BT:");
    snprintf(l2, sizeof(l2), "MX Ratster");
    c1 = AMBER;
  } else if (v.on) {
    snprintf(l1, sizeof(l1), "ruchy: %lu", v.moves);
    if (v.nextS >= 0) snprintf(l2, sizeof(l2), "nastepny: %d s", v.nextS);
    else snprintf(l2, sizeof(l2), "rusza...");
  } else {
    snprintf(l1, sizeof(l1), "szczur spi");
    snprintf(l2, sizeof(l2), "A = wlacz");
    c1 = DIM;
  }
  cv.setTextColor(c1);
  cv.drawString(l1, px + pw / 2, 72, &fonts::Font2);
  cv.setTextColor(c1 == AMBER ? WHITE : DIM);
  cv.drawString(l2, px + pw / 2, 90, &fonts::Font2);

  // podpowiedz przyciskow
  cv.setTextDatum(bottom_center);
  cv.setTextColor(DIM);
  cv.drawString("A: ON/OFF    B: wyjscie", 120, 134, &fonts::Font2);
}

}  // namespace ratster
