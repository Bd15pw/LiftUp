// Test licznika powtorzen na symulowanych seriach.
// Kompilacja i uruchomienie (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-firmware tools/test/test_reps.cpp -o /tmp/test_reps && /tmp/test_reps
//
// Symulacja: pionowy ruch ciezaru z bledem czujnika (bias), szumem i drganiami.
// Sprawdzamy, czy wykryto wlasciwa liczbe powtorzen i czy srednia predkosc
// oraz zakres ruchu zgadzaja sie z tym, co zasymulowano.

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "rep_detector.h"

using namespace liftup;

static const float DT = 1.0f / 208.0f;
static const float PI_F = 3.14159265f;
static int fails = 0;

struct Sim {
  std::mt19937 rng{42};
  std::normal_distribution<float> n01{0.0f, 1.0f};
  std::vector<float> aVert, accNorm, gyro;
  float biasG = 0.0f;       // blad czujnika w pionie [g]
  float restNoiseG = 0.003f;
  float moveNoiseG = 0.015f;
  float moveGyroDps = 25.0f;

  void rest(float sec, float noiseG) {
    int n = (int)(sec / DT);
    for (int i = 0; i < n; i++) push(0.0f, noiseG, 1.0f);
  }
  // Ruch pionowy z profilem sinusoidalnym: dystans [m] (+ w gore), czas [s].
  void sine(float dist, float dur) {
    int n = (int)(dur / DT);
    float vpk = dist * PI_F / (2.0f * dur);
    for (int i = 0; i < n; i++) {
      float t = (i + 0.5f) * DT;
      float a = vpk * PI_F / dur * cosf(PI_F * t / dur);  // m/s^2
      push(a / 9.81f, moveNoiseG, moveGyroDps);
    }
  }
  // Ciezkie powtorzenie: szybki start, dlugi odcinek STALEJ predkosci, hamowanie.
  void grind(float vConst, float tConst) {
    float tr = 0.25f;  // czas rozpedzania i hamowania
    int nr = (int)(tr / DT), nc = (int)(tConst / DT);
    float a = vConst / tr;
    for (int i = 0; i < nr; i++) push(a / 9.81f, moveNoiseG, moveGyroDps);
    for (int i = 0; i < nc; i++) push(0.0f, 0.006f, 5.0f);  // malo drgan, malo obrotu
    for (int i = 0; i < nr; i++) push(-a / 9.81f, moveNoiseG, moveGyroDps);
  }
  void push(float aTrueG, float noiseG, float gyroDps) {
    float noise = noiseG * n01(rng);
    aVert.push_back(aTrueG + biasG + noise);
    accNorm.push_back(1.0f + aTrueG + noise);
    gyro.push_back(fabsf(gyroDps * n01(rng)));
  }
};

static std::vector<Rep> run(Sim &s, RepDetector &d) {
  std::vector<Rep> out;
  for (size_t i = 0; i < s.aVert.size(); i++) {
    int n = d.update(s.aVert[i], s.accNorm[i], s.gyro[i], DT);
    for (int k = 0; k < n; k++) out.push_back(d.reps[k]);
  }
  return out;
}

// Jak run(), ale czesc probek "ginie" (petla nie nadaza, jak na plytce przy
// Bluetooth): kolejna probka ma wtedy dluzszy dt. Srednio ok. 130-150 Hz.
static std::vector<Rep> runJitter(Sim &s, RepDetector &d, float dropProb) {
  std::vector<Rep> out;
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> u(0.0f, 1.0f);
  float dt = 0;
  for (size_t i = 0; i < s.aVert.size(); i++) {
    dt += DT;
    if (u(rng) < dropProb) continue;
    int n = d.update(s.aVert[i], s.accNorm[i], s.gyro[i], dt);
    dt = 0;
    for (int k = 0; k < n; k++) out.push_back(d.reps[k]);
  }
  return out;
}

static void check(bool ok, const char *name, float got, float want) {
  printf("%s %-44s wynik %7.3f  oczekiwane %7.3f\n", ok ? "OK  " : "FAIL", name, got, want);
  if (!ok) fails++;
}

static void expectReps(const char *title, const std::vector<Rep> &reps,
                       const std::vector<float> &meanV, const std::vector<float> &rom) {
  printf("\n== %s ==\n", title);
  check(reps.size() == meanV.size(), "liczba powtorzen", (float)reps.size(), (float)meanV.size());
  for (size_t i = 0; i < reps.size() && i < meanV.size(); i++) {
    char buf[64];
    snprintf(buf, sizeof buf, "powt. %zu srednia predkosc [m/s]", i + 1);
    check(fabsf(reps[i].meanVel - meanV[i]) <= 0.05f * meanV[i] + 0.01f, buf, reps[i].meanVel, meanV[i]);
    snprintf(buf, sizeof buf, "powt. %zu zakres ruchu [m]", i + 1);
    check(fabsf(reps[i].rom - rom[i]) <= 0.03f, buf, reps[i].rom, rom[i]);
  }
}

int main() {
  // 1) Przysiad: 4 powtorzenia z pauza u gory, predkosc spada (zmeczenie).
  //    Blad czujnika 0.01 g (tyle wyszlo w tescie na biurku).
  {
    Sim s; s.biasG = 0.01f;
    RepDetector d;
    float depth = 0.50f;
    std::vector<float> mv = {0.60f, 0.55f, 0.50f, 0.42f}, rom;
    s.rest(1.5f, s.restNoiseG);
    for (float m : mv) {
      s.sine(-depth, 1.2f);            // w dol
      s.sine(depth, depth / m);        // w gore, srednia = m
      s.rest(0.8f, 0.006f);            // zablokowanie, drgania rak
      rom.push_back(depth);
    }
    s.rest(1.0f, s.restNoiseG);
    // srednia sinusa = 2/pi * vpk = dist/dur -> dur = dist/m
    expectReps("Przysiad 4x, pauza u gory, bias 0.01 g", run(s, d), mv, rom);
  }
  // 2) Wyciag (triceps): stos stoi na dole, idzie w gore 0.30 m, wraca, stoi.
  {
    Sim s; s.biasG = -0.008f;
    RepDetector d;
    std::vector<float> mv = {0.80f, 0.75f, 0.70f}, rom = {0.30f, 0.30f, 0.30f};
    s.rest(1.0f, s.restNoiseG);
    for (float m : mv) {
      s.sine(0.30f, 0.30f / m);
      s.sine(-0.30f, 0.9f);
      s.rest(0.6f, s.restNoiseG);
    }
    expectReps("Wyciag 3x, stos na dole, bias -0.008 g", run(s, d), mv, rom);
  }
  // 3) Touch-and-go: 3 powtorzenia bez pauzy, wynik dopiero po zatrzymaniu.
  {
    Sim s; s.biasG = 0.005f;
    RepDetector d;
    std::vector<float> mv = {0.50f, 0.48f, 0.45f}, rom = {0.40f, 0.40f, 0.40f};
    s.rest(1.0f, s.restNoiseG);
    for (float m : mv) {
      s.sine(-0.40f, 0.9f);
      s.sine(0.40f, 0.40f / m);
    }
    s.rest(1.0f, 0.006f);
    expectReps("Touch-and-go 3x bez pauzy", run(s, d), mv, rom);
  }
  // 4) Ciezkie, wolne powtorzenie ze stala predkoscia 0.20 m/s przez 1.5 s.
  //    Nie moze sie rozpasc na dwa powtorzenia.
  {
    Sim s; s.biasG = 0.01f;
    RepDetector d;
    s.rest(1.0f, s.restNoiseG);
    s.sine(-0.45f, 1.5f);
    s.grind(0.20f, 1.5f);
    s.rest(1.0f, 0.006f);
    float rom = 0.20f * 0.25f + 0.20f * 1.5f;           // rozpedzanie/hamowanie + staly odcinek
    float mean = rom / (0.25f * 2 + 1.5f);
    expectReps("Wolne powtorzenie 0.2 m/s (grind)", run(s, d), {mean}, {rom});
  }
  // 6) Przysiad jak w 1), ale z nierownym probkowaniem (ok. 35% probek ginie).
  {
    Sim s; s.biasG = 0.01f;
    RepDetector d;
    d.quietWindow = 24;
    std::vector<float> mv = {0.60f, 0.50f, 0.40f}, rom = {0.5f, 0.5f, 0.5f};
    s.rest(1.5f, s.restNoiseG);
    for (float m : mv) {
      s.sine(-0.5f, 1.2f);
      s.sine(0.5f, 0.5f / m);
      s.rest(0.8f, 0.006f);
    }
    s.rest(1.0f, s.restNoiseG);
    expectReps("Przysiad 3x, nierowne probkowanie ~135 Hz", runJitter(s, d, 0.35f), mv, rom);
  }
  // 7) Ruch z duzym bledem (jak machanie w reku): predkosc nie wraca do 0,
  //    ale po 2 s spokoju ruch i tak musi sie zakonczyc.
  {
    Sim s;
    RepDetector d;
    s.rest(1.0f, s.restNoiseG);
    s.biasG = 0.06f;
    s.sine(0.4f, 0.6f);
    s.sine(-0.4f, 0.8f);
    s.biasG = 0.0f;
    s.rest(2.0f, s.restNoiseG);
    run(s, d);
    printf("\n== Duzy dryf, potem spokoj ==\n");
    check(d.segEnded == 1 && !d.inSegment, "ruch zakonczony po spokoju", d.segEnded, 1);
  }
  // 5) Seria sie zaczyna, gdy urzadzenie juz lezy (bez ruchu) - zero powtorzen.
  {
    Sim s; s.biasG = 0.01f;
    RepDetector d;
    s.rest(5.0f, s.restNoiseG);
    expectReps("Sam bezruch - zero powtorzen", run(s, d), {}, {});
  }

  printf(fails ? "\n%d sprawdzen nie przeszlo\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
