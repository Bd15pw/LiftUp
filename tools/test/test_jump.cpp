// Test wykrywania skokow (tryb JUMP) na symulowanych danych.
// Kompilacja i uruchomienie (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-sticks3 tools/test/test_jump.cpp -o /tmp/test_jump && /tmp/test_jump
//
// Symulacja |a| czujnika na kostce: stanie (1 g), odbicie (do ok. 2,5 g),
// lot (ok. 0,1 g + ruchy nogi), ladowanie (uderzenie 4-6 g), z szumem
// i nierownym odstepem probek (jak na urzadzeniu).

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "jump_detector.h"

using namespace liftup;

static int fails = 0;

struct Sim {
  std::mt19937 rng{7};
  std::normal_distribution<float> n01{0.0f, 1.0f};
  std::uniform_real_distribution<float> jit{-0.0007f, 0.0007f};
  std::vector<float> a, dt;
  double t = 0;

  float step() { float d = 0.005f + jit(rng); dt.push_back(d); t += d; return d; }

  void stand(float sec) {
    double end = t + sec;
    while (t < end) { step(); a.push_back(1.0f + 0.02f * n01(rng)); }
  }
  // skok z zadanym czasem lotu
  // legSpike = szczyt |a| przy ruchu nog w locie (podkurczenie, zamach),
  // flightBase = |a| w locie poza tym ruchem
  void jump(float flight, float landPeak = 5.0f, float legSpike = 0.6f, float flightBase = 0.1f) {
    // ugiecie (odciazenie) 0,25 s, odbicie 0,25 s do 2,5 g
    double s = t;
    while (t < s + 0.25) { step(); a.push_back(0.8f + 0.03f * n01(rng)); }
    s = t;
    while (t < s + 0.25) {
      step();
      float p = (float)((t - s) / 0.25);
      a.push_back(1.0f + 1.5f * sinf(3.14159f * p) + 0.05f * n01(rng));
    }
    // koniec odbicia: spadek z 1 g do 0 g w 30 ms, oderwanie przy ok. 0 g
    // (prog 0,45 g przekraczany ok. 16 ms przed oderwaniem)
    s = t;
    while (t < s + 0.03) {
      step();
      a.push_back(1.0f - (float)((t - s) / 0.03) + 0.03f * n01(rng));
    }
    // lot: ok. 0,1 g + ruch nogi w polowie (do 0,7 g)
    double takeoff = t, land = t + flight;
    while (t < land) {
      step();
      float ph = (float)((t - takeoff) / flight);
      float leg = (ph > 0.4f && ph < 0.55f) ? legSpike * sinf((ph - 0.4f) / 0.15f * 3.14159f) : 0;
      a.push_back(flightBase + leg + 0.04f * fabsf(n01(rng)));
    }
    // ladowanie: wzrost do landPeak w 20 ms, potem wygaszenie
    s = t;
    while (t < s + 0.02) { step(); a.push_back(0.1f + (landPeak - 0.1f) * (float)((t - s) / 0.02)); }
    s = t;
    while (t < s + 0.3) {
      step();
      float k = (float)((t - s) / 0.3);
      // |a| to dlugosc wektora - nie moze byc ujemna
      a.push_back(fabsf(1.0f + (landPeak - 1.0f) * expf(-8 * k) * cosf(30 * k)) + 0.05f * n01(rng));
    }
  }
  void walk(float sec) {
    double end = t + sec, s = t;
    while (t < end) {
      step();
      float ph = fmodf((float)(t - s), 1.0f);
      a.push_back(1.0f + 0.6f * sinf(6.283f * ph) + (ph < 0.03f ? 2.5f : 0) + 0.1f * n01(rng));
    }
  }
};

static void check(const char *name, float got, float exp, float tol) {
  bool ok = fabsf(got - exp) <= tol;
  if (!ok) fails++;
  printf("%s %-44s wynik %7.3f  oczekiwane %7.3f\n", ok ? "OK  " : "BLAD", name, got, exp);
}

int main() {
  // 1) trzy skoki o roznym czasie lotu
  {
    Sim s;
    float flights[] = {0.40f, 0.50f, 0.60f};
    s.stand(1.0f);
    for (float f : flights) { s.jump(f); s.stand(1.5f); }
    JumpDetector d;
    d.onBelt = false;   // symulacja kostki
    std::vector<Jump> out;
    for (size_t i = 0; i < s.a.size(); i++)
      if (d.update(s.a[i], s.dt[i])) out.push_back(d.last);
    check("3 skoki: liczba", (float)out.size(), 3, 0);
    for (size_t i = 0; i < out.size() && i < 3; i++) {
      // Detektor mierzy czas miedzy progami: oderwanie przy 0,45 g (w symulacji
      // ok. 16,5 ms przed 0 g) i ladowanie przy 0,8 g (ok. 3 ms po dotknieciu).
      // Sprawdzamy, czy ten czas jest zmierzony dokladnie (+-1,5 cm).
      float fl = flights[i] + 0.0165f + 0.0029f;
      float expH = 9.81f * fl * fl / 8 * 100;
      char n[64];
      snprintf(n, sizeof(n), "skok %zu: wysokosc [cm]", i + 1);
      check(n, out[i].heightM * 100, expH, 1.5f);
    }
  }
  // 2) chodzenie i stanie - zero skokow
  {
    Sim s;
    s.stand(1.0f); s.walk(10.0f); s.stand(1.0f);
    JumpDetector d;
    d.onBelt = false;   // symulacja kostki
    int n = 0;
    for (size_t i = 0; i < s.a.size(); i++) n += d.update(s.a[i], s.dt[i]);
    check("chodzenie: liczba skokow", (float)n, 0, 0);
  }
  // 3) seria 5 skokow z krotkim kontaktem (do RSI w przyszlosci)
  {
    Sim s;
    s.stand(1.0f);
    for (int i = 0; i < 5; i++) { s.jump(0.45f, 6.0f); }
    s.stand(1.0f);
    JumpDetector d;
    d.onBelt = false;   // symulacja kostki
    int n = 0;
    for (size_t i = 0; i < s.a.size(); i++) n += d.update(s.a[i], s.dt[i]);
    check("5 skokow pod rzad: liczba", (float)n, 5, 0);
  }
  // 4) skok z zamachem: w locie nogi sie ruszaja mocno (szczyt 3 g w polowie
  //    lotu, wyzsze tlo 0,3 g) - nie moze to byc uznane za ladowanie
  {
    Sim s;
    s.stand(1.0f);
    s.jump(0.55f, 5.0f, 3.0f, 0.3f);
    s.stand(1.5f);
    s.jump(0.60f, 6.0f, 2.5f, 0.35f);
    s.stand(1.5f);
    JumpDetector d;
    d.onBelt = false;   // symulacja kostki
    std::vector<Jump> out;
    for (size_t i = 0; i < s.a.size(); i++)
      if (d.update(s.a[i], s.dt[i])) out.push_back(d.last);
    check("zamach (ruch nog w locie): liczba", (float)out.size(), 2, 0);
    if (out.size() == 2) {
      float fl = 0.60f + 0.0165f + 0.0029f;
      check("zamach: wysokosc 2. skoku [cm]", out[1].heightM * 100, 9.81f * fl * fl / 8 * 100, 2.0f);
    }
  }
  printf(fails ? "\nBLEDY: %d\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
