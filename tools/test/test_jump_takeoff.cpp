// Test wysokosci skoku z predkosci odbicia (urzadzenie na pasie).
// Symulacja skoku z zamachem (CMJ) w 3D: stanie, zejscie w dol z
// pochyleniem miednicy, odbicie, lot, ladowanie (tez na skrzyni).
// Czujnik z bledem zera, bledem skali 1,2 % i szumem, jak na urzadzeniu.
// W symulacji blad wynosi do ok. 1 cm; tolerancja 2,5 cm zostawia zapas.
// Prawdziwa dokladnosc - do sprawdzenia na prawdziwych skokach.
//
// Kompilacja i uruchomienie (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-sticks3 tools/test/test_jump_takeoff.cpp -o /tmp/tjt && /tmp/tjt

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "jump_detector.h"

using namespace liftup;

static int fails = 0;
static void check(const char *name, float got, float want, float tol) {
  bool ok = fabsf(got - want) <= tol;
  printf("%s %-50s %8.2f (oczekiwano %.2f +- %.2f)\n", ok ? "OK  " : "BLAD", name, got, want, tol);
  if (!ok) fails++;
}

struct S { float ax, ay, az, gx, gy, gz, dt; };

struct Sim {
  std::mt19937 rng{3};
  std::normal_distribution<float> n01{0.0f, 1.0f};
  std::uniform_real_distribution<float> jit{-0.0007f, 0.0007f};
  std::vector<S> out;
  float pitch = 0, prevPitch = 0;   // pochylenie (obrot wokol osi X czujnika) [rad]
  float vz = 0;

  // sf = sila wlasciwa w pionie [g] (1 = stanie, 0 = lot)
  // horiz = sila pozioma [g] (np. ruch bioder w przod)
  void push(float sf, float horiz, float dt) {
    // czujnik: os Z ~ w przod (pas), os Y ~ w gore; pochylenie obraca Y/Z
    float c = cosf(pitch), s = sinf(pitch);
    float ay = sf * c + horiz * s;
    float az = -sf * s + horiz * c;
    float gx = (pitch - prevPitch) / dt * 57.29578f;
    prevPitch = pitch;
    S q;
    q.ax = 0.006f + 0.003f * n01(rng);
    q.ay = 1.012f * ay - 0.007f + 0.003f * n01(rng);
    q.az = az + 0.005f + 0.003f * n01(rng);
    q.gx = gx + 0.5f + 0.2f * n01(rng);
    q.gy = -0.3f + 0.2f * n01(rng);
    q.gz = 0.4f + 0.2f * n01(rng);
    q.dt = dt;
    out.push_back(q);
  }
  float step() { return 0.005f + jit(rng); }

  void stand(float sec) {
    for (float t = 0; t < sec;) { float d = step(); t += d; pitch = 0; push(1.0f + 0.01f * n01(rng), 0, d); }
  }

  // Miekkie ladowanie na biodrze: |a| rosnie powoli (kolana amortyzuja),
  // szczyt tylko peakG po riseS sekundach.
  void softLand(float peakG, float riseS) {
    for (float t = 0; t < riseS;) {
      float d = step(); t += d;
      push(0.05f + (peakG - 0.05f) * sinf(1.5708f * fminf(t / riseS, 1.0f)), 0, d);
    }
    for (float t = 0; t < 0.4f;) {
      float d = step(); t += d;
      push(1.0f + (peakG - 1.0f) * expf(-6 * t / 0.4f) + 0.03f * n01(rng), 0, d);
    }
  }
  // Zamach rekami przed skokiem: krotki wzrost |a| (ponad 1,25 g), potem
  // gleboki spadek przy szybkim zejsciu w dol (do dipG).
  void armSwingDip(float dipG) {
    // pole nad 1 g = pole pod 1 g, wiec predkosc na koncu = 0
    for (float t = 0; t < 0.2229f;) { float d = step(); t += d; push(1.0f + 0.35f * sinf(3.14159f * t / 0.2229f), 0, d); }
    for (float t = 0; t < 0.12f;) { float d = step(); t += d; push(1.0f - (1.0f - dipG) * sinf(3.14159f * t / 0.12f), 0, d); }
  }

  // Prawdziwy CMJ na biodrze (test 2026-12-29, "X za krotki 127 ms 72%"):
  // szybkie zejscie w dol daje |a| ponizej 0,45 g przez ok. 130 ms, zaraz
  // potem hamowanie ok. 1,7 g i odbicie. Poprzedza je zamach rekami (> 1,25 g).
  // Zwraca prawdziwa predkosc oderwania [m/s].
  float cmjDeepDip(float vTarget, float landPeakG) {
    // zamach (pole nad 1 g rownowazy pole pod 1 g w calym ruchu w dol)
    vz = 0;
    auto seg = [&](float T, auto sfFn) {
      for (float t = 0; t < T;) {
        float d = step(); t += d;
        float sf = sfFn(fminf(t / T, 1.0f));
        vz += (sf - 1.0f) * 9.81f * d;
        push(sf, 0, d);
      }
    };
    seg(0.15f, [](float x) { return 1.0f + 0.3f * sinf(3.14159f * x); });     // zamach
    seg(0.20f, [](float x) { return 1.0f - 0.85f * sinf(3.14159f * x); });    // zejscie: do 0,15 g
    // hamowanie: wyzerowac predkosc w dol
    float vDown = vz;                               // ujemna
    float Tb = 0.25f;
    float A = -vDown / 9.81f * 3.14159f / (2 * Tb);  // [g]
    seg(Tb, [&](float x) { return 1.0f + A * sinf(3.14159f * x); });
    // odbicie i koniec odbicia jak w cmj()
    float T2 = 0.25f, unloadT = 0.05f;
    float vGain = vTarget + 9.81f * unloadT / 2 - vz;
    float B = vGain / 9.81f * 3.14159f / (2 * T2);
    seg(T2, [&](float x) { return 1.0f + B * sinf(3.14159f * x); });
    for (float t = 0; t < unloadT;) {
      float d = step(); t += d;
      float x = t / unloadT; if (x > 1) x = 1;
      float sf = 1.0f - x;
      float dEff = d - (t > unloadT ? t - unloadT : 0);
      vz += (sf - 1.0f) * 9.81f * dEff;
      push(sf, 0, d);
    }
    float vTo = vz;
    float tf = 2 * vTo / 9.81f;
    for (float t = 0; t < tf;) { float d = step(); t += d; push(0.03f * fabsf(n01(rng)), 0, d); }
    softLand(landPeakG, 0.12f);
    return vTo;
  }

  // Zejscie ze skrzyni: krotki spadek (|a| ok. 0,2 g, predkosc w dol),
  // ladowanie z uderzeniem.
  void stepDown() {
    for (float t = 0; t < 0.15f;) { float d = step(); t += d; push(1.0f - 0.4f * sinf(3.14159f * t / 0.15f), 0, d); }
    for (float t = 0; t < 0.25f;) { float d = step(); t += d; push(0.2f + 0.05f * fabsf(n01(rng)), 0, d); }
    for (float t = 0; t < 0.3f;) { float d = step(); t += d; float k = t / 0.3f; push(1.0f + 1.5f * expf(-12 * k) * cosf(15 * k), 0, d); }
  }

  // CMJ. Zwraca prawdziwa predkosc oderwania [m/s].
  // dropAtLand = o ile wyzej ladujemy niz sie odbijamy (skrzynia) [m]
  float cmj(float vTarget, float boxM = 0.0f, float lean = 0.35f, float softPeakG = 0.0f,
            float floorG = 0.0f) {
    vz = 0;
    // 1) zejscie w dol 0,5 s: z = -0.15 (1 - cos), pochylenie do lean
    float T1 = 0.5f;
    for (float t = 0; t < T1;) {
      float d = step(); t += d;
      float a = -0.15f * (3.14159f / T1) * (3.14159f / T1) * cosf(3.14159f * t / T1);
      pitch = lean * sinf(3.14159f * 0.5f * t / T1);
      vz += a * d;
      push(1.0f + a / 9.81f, 0.05f * sinf(3.14159f * t / T1), d);
    }
    // 2) odbicie 0,3 s (sinus), pochylenie wraca do 0
    float T2 = 0.3f, unloadT = 0.05f;
    float vGain = vTarget + 9.81f * unloadT / 2;   // w fazie 3 tracimy g*T/2
    float A = vGain * 3.14159f / (2 * T2);
    for (float t = 0; t < T2;) {
      float d = step(); t += d;
      float a = A * sinf(3.14159f * t / T2);
      pitch = lean * cosf(3.14159f * 0.5f * t / T2);
      vz += a * d;
      push(1.0f + a / 9.81f, 0, d);
    }
    pitch = 0;
    // 3) koniec odbicia: sila spada liniowo do 0
    for (float t = 0; t < unloadT;) {
      float d = step(); t += d;
      float x = t / unloadT; if (x > 1) x = 1;
      float sf = 1.0f - x * (1.0f - floorG);
      // predkosc oderwania liczymy dokladnie do konca rampy (sf = 0);
      // dalej to juz lot
      float dEff = d - (t > unloadT ? t - unloadT : 0);
      vz += (sf - 1.0f) * 9.81f * dEff;
      push(sf, 0, d);
    }
    float vTo = vz;
    // 4) lot do wysokosci boxM: z(t) = vTo t - g t^2/2 = boxM (opadanie)
    float disc = vTo * vTo - 2 * 9.81f * boxM;
    float tf = (vTo + sqrtf(disc > 0 ? disc : 0)) / 9.81f;
    for (float t = 0; t < tf;) {
      float d = step(); t += d;
      // floorG: na biodrze w locie |a| nie spada do zera (podkurczenie nog)
      push(floorG + 0.03f * fabsf(n01(rng)), 0, d);
    }
    // 5) ladowanie
    if (softPeakG > 0) { softLand(softPeakG, 0.12f); return vTo; }
    for (float t = 0; t < 0.3f;) {
      float d = step(); t += d;
      float k = t / 0.3f;
      push(1.0f + 3.0f * expf(-15 * k) * cosf(20 * k), 0, d);
    }
    return vTo;
  }
};

int main() {
  // 1) trzy skoki CMJ na pasie, rozne wysokosci
  {
    Sim s;
    float vs[3] = {2.2f, 2.6f, 3.0f};
    float vTrue[3];
    s.stand(1.5f);
    for (int i = 0; i < 3; i++) { vTrue[i] = s.cmj(vs[i]); s.stand(2.0f); }
    JumpDetector d;
    d.onBelt = true;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("pas: liczba skokow", (float)out.size(), 3, 0);
    for (size_t i = 0; i < out.size() && i < 3; i++) {
      float h = vTrue[i] * vTrue[i] / (2 * 9.81f) * 100;
      char n[80];
      snprintf(n, sizeof(n), "pas, skok %zu: wysokosc z predkosci odbicia [cm]", i + 1);
      check(n, out[i].hTakeoffM * 100, h, 2.5f);
      snprintf(n, sizeof(n), "pas, skok %zu: pokazany wynik [cm]", i + 1);
      check(n, out[i].heightM * 100, h, 2.5f);
    }
  }
  // 2) skok na skrzynie 50 cm: czas lotu krotszy, predkosc odbicia nie
  {
    Sim s;
    s.stand(1.5f);
    float vTrue = s.cmj(3.2f, 0.45f);
    s.stand(2.0f);
    JumpDetector d;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("skrzynia: liczba skokow", (float)out.size(), 1, 0);
    if (out.size() == 1) {
      float h = vTrue * vTrue / (2 * 9.81f) * 100;
      check("skrzynia: wynik z predkosci odbicia [cm]", out[0].heightM * 100, h, 2.5f);
      printf("     (dla porownania z czasu lotu: %.1f cm - zanizone, bo ladowanie wyzej)\n",
             out[0].hFlightM * 100);
    }
  }
  // 3) bez spokojnego stania przed skokiem: brak predkosci odbicia,
  //    wynik z czasu lotu
  {
    Sim s;
    s.stand(0.2f);
    float vTrue = s.cmj(2.6f);
    s.stand(1.0f);
    JumpDetector d;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("bez stania: liczba skokow", (float)out.size(), 1, 0);
    if (out.size() == 1) {
      check("bez stania: predkosc odbicia nieznana", out[0].hTakeoffM, 0, 0);
      float tf = 2 * vTrue / 9.81f + 0.012f;   // progi lotu (patrz test_jump.cpp)
      check("bez stania: wynik z czasu lotu [cm]", out[0].heightM * 100, 9.81f * tf * tf / 8 * 100, 2.5f);
    }
  }
  // 4) Pas, prawdziwy test 2026-12-29 ("X za dlugi"): miekkie ladowanie
  //    (na biodrze szczyt tylko 1,4-1,7 g, narasta 0,12 s) i zamach rekami
  //    z glebokim spadkiem |a| przed skokiem.
  {
    Sim s;
    s.stand(1.5f);
    float vs[3] = {2.4f, 2.7f, 2.9f};
    float peaks[3] = {1.15f, 1.6f, 1.8f};   // 1. skok: bardzo miekko, bez uderzenia
    float vTrue[3];
    for (int i = 0; i < 3; i++) {
      if (i == 1) s.armSwingDip(0.35f);
      vTrue[i] = s.cmj(vs[i], 0.0f, 0.35f, peaks[i]);
      s.stand(2.0f);
    }
    JumpDetector d;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("pas, miekkie ladowanie: liczba skokow", (float)out.size(), 3, 0);
    check("pas, miekkie ladowanie: odrzucone", (float)d.rejectCount, 0, 0);
    for (size_t i = 0; i < out.size() && i < 3; i++) {
      float h = vTrue[i] * vTrue[i] / (2 * 9.81f) * 100;
      char n[80];
      snprintf(n, sizeof(n), "pas, miekkie ladowanie, skok %zu [cm]", i + 1);
      check(n, out[i].heightM * 100, h, 2.5f);
    }
  }
  // 5) Pas, test 2026-12-29 nr 2 ("X za krotki 127 ms 72%"): gleboki spadek
  //    |a| przy szybkim zejsciu w dol, potem hamowanie ok. 1,7 g.
  {
    Sim s;
    s.stand(1.5f);
    float vs[3] = {2.5f, 2.7f, 2.6f};
    float vTrue[3];
    for (int i = 0; i < 3; i++) { vTrue[i] = s.cmjDeepDip(vs[i], 1.5f); s.stand(2.0f); }
    JumpDetector d;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("pas, gleboki przysiad: liczba skokow", (float)out.size(), 3, 0);
    check("pas, gleboki przysiad: odrzucone", (float)d.rejectCount, 0, 0);
    for (size_t i = 0; i < out.size() && i < 3; i++) {
      float h = vTrue[i] * vTrue[i] / (2 * 9.81f) * 100;
      char n[80];
      snprintf(n, sizeof(n), "pas, gleboki przysiad, skok %zu [cm]", i + 1);
      check(n, out[i].heightM * 100, h, 2.5f);
    }
  }
  // 6) Pas, test 2026-12-29 nr 3: skok na skrzynie 30 cm (wyniki 18 i 7 cm,
  //    potem nic). W locie |a| na biodrze tylko do ok. 0,2 g, po kazdym
  //    skoku zejscie ze skrzyni.
  {
    Sim s;
    s.stand(1.5f);
    float vs[3] = {2.6f, 2.8f, 2.7f};
    float vTrue[3];
    for (int i = 0; i < 3; i++) {
      vTrue[i] = s.cmj(vs[i], 0.30f, 0.45f, 1.6f, 0.22f);
      s.stand(1.0f);
      s.stepDown();
      s.stand(1.5f);
    }
    JumpDetector d;
    std::vector<Jump> out;
    for (auto &q : s.out)
      if (d.updateFull(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt)) out.push_back(d.last);
    check("skrzynia 30 cm: liczba skokow", (float)out.size(), 3, 0);
    for (size_t i = 0; i < out.size() && i < 3; i++) {
      float h = vTrue[i] * vTrue[i] / (2 * 9.81f) * 100;
      char n[80];
      snprintf(n, sizeof(n), "skrzynia 30 cm, skok %zu: z predkosci odbicia [cm]", i + 1);
      check(n, out[i].hTakeoffM * 100, h, 3.0f);
    }
  }
  printf(fails ? "\nBLEDY: %d\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
