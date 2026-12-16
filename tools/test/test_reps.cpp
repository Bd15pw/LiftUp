// Test licznika powtorzen (tryb LIFT): start serii, tempo, zdejmowanie
// sztangi ze stojaka. Symulowane dane, bez plytki.
// Kompilacja i uruchomienie (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-sticks3 tools/test/test_reps.cpp -o /tmp/test_reps && /tmp/test_reps
//
// Symulacja: pionowa predkosc ciezaru sklada sie z gladkich ruchow
// (polowa sinusa), z ktorych liczymy przyspieszenie dla czujnika.
// Do tego szum, nierowny odstep probek i "krecenie sie" (wyjscie ze stojaka).

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "rep_detector.h"

using namespace liftup;

static int fails = 0;

static void check(const char *name, float got, float want, float tol) {
  bool ok = fabsf(got - want) <= tol;
  printf("%s %-48s %8.3f (oczekiwano %.3f +- %.3f)\n", ok ? "OK  " : "BLAD", name, got, want, tol);
  if (!ok) fails++;
}

struct Sim {
  std::mt19937 rng{11};
  std::normal_distribution<float> n01{0.0f, 1.0f};
  std::uniform_real_distribution<float> jit{-0.0007f, 0.0007f};
  std::vector<float> aVert, aNorm, gyro, dt;
  double t = 0;

  float step() { float d = 0.005f + jit(rng); dt.push_back(d); t += d; return d; }
  void push(float a, float g) {
    aVert.push_back(a + 0.003f * n01(rng));
    aNorm.push_back(1.0f + a + 0.003f * n01(rng));
    gyro.push_back(fabsf(g + 1.0f * n01(rng)));
  }
  // bezruch (stojak, pauza, pozycja startowa)
  void still(float sec) {
    double end = t + sec;
    while (t < end) { step(); push(0, 0); }
  }
  // ruch o disp metrow (+ w gore, - w dol) w czasie sec, predkosc = pol sinusa
  void move(float disp, float sec) {
    double s = t;
    float vPrev = 0;
    while (t < s + sec) {
      float d = step();
      float x = (float)((t - s) / sec);
      if (x > 1) x = 1;
      float v = disp * 3.14159f / (2 * sec) * sinf(3.14159f * x);
      push((v - vPrev) / d / 9.81f, 5.0f);
      vPrev = v;
    }
  }
  // krecenie sie ze sztanga (wyjscie ze stojaka, ustawianie stop):
  // drgania 2 Hz +-0,12 g i obroty, bez przesuniecia w pionie
  void shake(float sec) {
    double s = t;
    while (t < s + sec) {
      step();
      push(0.12f * sinf(2 * 3.14159f * 2.0f * (float)(t - s)), 40.0f);
    }
  }
};

struct Result {
  std::vector<Rep> reps;
  double armT = -1;
  uint16_t noEcc = 0;
};

static Result run(Sim &s, bool fromTop) {
  RepDetector d;
  d.quietWindow = 30;   // jak w firmware
  d.startFromTop = fromTop;
  d.resetSet();
  Result r;
  double t = 0;
  for (size_t i = 0; i < s.aVert.size(); i++) {
    t += s.dt[i];
    int n = d.update(s.aVert[i], s.aNorm[i], s.gyro[i], s.dt[i]);
    if (d.justArmed) r.armT = t;
    for (int k = 0; k < n; k++) r.reps.push_back(d.reps[k]);
  }
  r.noEcc = d.noEccRejects;
  return r;
}

int main() {
  // 1) Przysiad: stojak, wejscie pod sztange, zdjecie (6 cm w gore),
  //    wyjscie, 4,5 s spokoju, 3 powtorzenia z pauza 0,3 s na dole.
  {
    Sim s;
    s.still(3.0f);
    s.shake(0.5f);
    s.still(1.0f);
    s.move(0.06f, 0.6f);
    s.shake(1.5f);
    double before = s.t;
    s.still(4.5f);
    double armExpected = before + 4.0;
    for (int i = 0; i < 3; i++) {
      s.move(-0.5f, 1.5f);
      s.still(0.3f);
      s.move(0.5f, 0.8f);
      s.still(1.0f);
    }
    Result r = run(s, true);
    check("przysiad: GOTOWE po 4 s spokoju [s]", (float)r.armT, (float)armExpected, 0.1f);
    check("przysiad: liczba powtorzen", (float)r.reps.size(), 3, 0);
    for (auto &p : r.reps) {
      check("przysiad: faza w dol [s]", p.eccS, 1.5f, 0.12f);
      check("przysiad: pauza na dole [s]", p.pauseS, 0.3f, 0.12f);
      check("przysiad: faza w gore [s]", p.duration, 0.8f, 0.08f);
      check("przysiad: zakres [m]", p.rom, 0.5f, 0.05f);
    }
  }

  // 2) Przysiad, gorszy przypadek: pod sztanga stoi spokojnie 5 s jeszcze
  //    NA STOJAKU (GOTOWE za wczesnie), potem zdjecie az 12 cm w gore.
  //    Zdjecie nie ma fazy w dol, wiec nie moze byc powtorzeniem.
  {
    Sim s;
    s.still(2.0f);
    s.shake(0.4f);
    s.still(5.0f);
    s.move(0.12f, 0.7f);
    s.shake(1.0f);
    s.still(1.0f);
    for (int i = 0; i < 3; i++) {
      s.move(-0.45f, 1.2f);
      s.still(0.2f);
      s.move(0.45f, 0.7f);
      s.still(0.8f);
    }
    Result r = run(s, true);
    check("zdjecie 12 cm po GOTOWE: liczba powtorzen", (float)r.reps.size(), 3, 0);
    check("zdjecie 12 cm: odrzucone fazy bez zejscia", (float)r.noEcc, 1, 0);
  }

  // 3) Touch-and-go (bez pauz), start z gory
  {
    Sim s;
    s.shake(0.5f);
    s.still(4.3f);
    for (int i = 0; i < 4; i++) {
      s.move(-0.4f, 1.0f);
      s.move(0.4f, 0.7f);
    }
    s.still(1.5f);
    Result r = run(s, true);
    check("touch-and-go: liczba powtorzen", (float)r.reps.size(), 4, 0);
    if (r.reps.size() == 4) {
      check("touch-and-go: faza w dol [s]", r.reps[2].eccS, 1.0f, 0.1f);
      check("touch-and-go: pauza [s]", r.reps[2].pauseS, 0.0f, 0.06f);
      check("touch-and-go: faza w gore [s]", r.reps[2].duration, 0.7f, 0.08f);
    }
  }

  // 4) Martwy ciag / wyciag: start z dolu. Ruch przed GOTOWE jest pomijany.
  //    Pierwsze powtorzenie nie ma fazy w dol; kolejne maja opuszczenie
  //    poprzedniego i czas na dole.
  {
    Sim s;
    s.still(1.0f);
    s.move(0.4f, 1.0f);    // proba przed GOTOWE - nie liczy sie
    s.still(0.5f);
    s.move(-0.4f, 1.0f);
    s.still(4.5f);
    for (int i = 0; i < 3; i++) {
      s.move(0.5f, 0.9f);
      s.still(0.5f);
      s.move(-0.5f, 1.0f);
      s.still(1.5f);
    }
    Result r = run(s, false);
    check("start z dolu: liczba powtorzen", (float)r.reps.size(), 3, 0);
    if (r.reps.size() == 3) {
      check("start z dolu: 1. powt. faza w dol [s]", r.reps[0].eccS, 0, 0);
      check("start z dolu: 2. powt. faza w dol [s]", r.reps[1].eccS, 1.0f, 0.1f);
      check("start z dolu: 2. powt. czas na dole [s]", r.reps[1].pauseS, 1.5f, 0.12f);
      check("start z dolu: faza w gore [s]", r.reps[1].duration, 0.9f, 0.08f);
    }
  }

  // 5) Start z dolu, dluga przerwa na dole (odpoczynek) = bez fazy w dol
  {
    Sim s;
    s.still(4.5f);
    s.move(0.5f, 0.9f);
    s.still(0.5f);
    s.move(-0.5f, 1.0f);
    s.still(8.0f);
    s.move(0.5f, 0.9f);
    s.still(1.0f);
    Result r = run(s, false);
    check("dluga przerwa: liczba powtorzen", (float)r.reps.size(), 2, 0);
    if (r.reps.size() == 2) check("dluga przerwa: 2. powt. bez fazy w dol", r.reps[1].eccS, 0, 0);
  }

  printf(fails ? "\nBLEDY: %d\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
