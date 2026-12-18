// Podglad ekranu MX RATSTER na komputerze (bez sticka).
// Rysuje ekran tym samym kodem co firmware (ratster_draw.h) i wypisuje
// liste polecen rysowania; tools/test/preview_ratster.py robi z niej PNG.
//
//   g++ -I firmware/liftup-sticks3 tools/test/preview_ratster.cpp -o /tmp/pr
//   /tmp/pr > /tmp/rat.txt && python3 tools/test/preview_ratster.py /tmp/rat.txt podglad.png
#include <cstdio>
#include <cstdint>
namespace fonts { struct F { int size; }; F Font2{2}, Font4{4}; }
enum textdatum_t { top_left, top_right, middle_center, bottom_center };
struct Rec {
  int datum = 0; unsigned color = 0xFFFF;
  void setTextDatum(textdatum_t d) { datum = d; }
  void setTextColor(uint16_t c) { color = c; }
  void fillScreen(uint16_t c) { printf("rect 0 0 240 135 %u\n", c); }
  void fillRect(int x, int y, int w, int h, uint16_t c) { printf("rect %d %d %d %d %u\n", x, y, w, h, c); }
  void drawFastHLine(int x, int y, int w, uint16_t c) { printf("rect %d %d %d 1 %u\n", x, y, w, c); }
  void fillRoundRect(int x, int y, int w, int h, int r, uint16_t c) { printf("rrect %d %d %d %d %d %u\n", x, y, w, h, r, c); }
  void drawRoundRect(int x, int y, int w, int h, int r, uint16_t c) { printf("rrline %d %d %d %d %d %u\n", x, y, w, h, r, c); }
  void fillCircle(int x, int y, int r, uint16_t c) { printf("ell %d %d %d %d %u\n", x, y, r, r, c); }
  void fillEllipse(int x, int y, int rx, int ry, uint16_t c) { printf("ell %d %d %d %d %u\n", x, y, rx, ry, c); }
  void fillTriangle(int a, int b, int c2, int d, int e, int f, uint16_t c) { printf("tri %d %d %d %d %d %d %u\n", a, b, c2, d, e, f, c); }
  void drawLine(int a, int b, int c2, int d, uint16_t c) { printf("line %d %d %d %d 0 %u\n", a, b, c2, d, c); }
  void drawWideLine(int a, int b, int c2, int d, int r, uint16_t c) { printf("line %d %d %d %d %d %u\n", a, b, c2, d, r, c); }
  void fillArc(int x, int y, int r0, int r1, int a0, int a1, uint16_t c) { printf("arc %d %d %d %d %d %d %u\n", x, y, r0, r1, a0, a1, c); }
  void drawString(const char *s, int x, int y, fonts::F *f) { printf("text %d %d %d %d %u %s\n", x, y, f->size, datum, color, s); }
};
#include "ratster_draw.h"
int main() {
  Rec r;
  ratster::View views[] = {
    {true, true, 76, 42, 23, 1125},     // pracuje
    {true, true, 76, 43, 8, 2600},     // pracuje, inna klatka
    {false, true, 76, 43, -1, 1500},   // spi (OFF)
    {true, false, 76, 0, -1, 900},     // czeka na parowanie
  };
  for (auto &v : views) { printf("frame\n"); ratster::drawScreen(r, v); }
}
