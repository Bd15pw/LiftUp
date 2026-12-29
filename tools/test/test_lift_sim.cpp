// Symulacja calego toru LIFT (lift_pipeline.h) na danych "z czujnika":
// ruch sztangi w 3D -> akcelerometr i zyroskop (z szumem, bledem zera,
// kolysaniem i obrotem gryfu) -> fuzja -> licznik powtorzen.
//
// Sprawdza bledy zgloszone po pierwszym tescie na silowni (2026-12-17):
//  - wolne powtorzenia musza miec mniejsza predkosc niz szybkie
//    (wczesniej wolny ruch bywal brany za bezruch i wynik byl staly),
//  - wynik powtorzenia ma byc zaraz po dojsciu do gory, nie po serii.
//
// Kompilacja i uruchomienie (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-sticks3 tools/test/test_lift_sim.cpp -o /tmp/tls && /tmp/tls

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "lift_pipeline.h"

using namespace liftup;

static int fails = 0;
static void check(const char *name, float got, float want, float tol) {
  bool ok = fabsf(got - want) <= tol;
  printf("%s %-52s %8.3f (oczekiwano %.3f +- %.3f)\n", ok ? "OK  " : "BLAD", name, got, want, tol);
  if (!ok) fails++;
}

struct Vec { float x, y, z; };

// obrot o male katy: najpierw wokol X (rx), potem Y (ry), potem Z (rz) [rad]
static void rotMat(float rx, float ry, float rz, float R[3][3]) {
  float cx = cosf(rx), sx = sinf(rx), cy = cosf(ry), sy = sinf(ry), cz = cosf(rz), sz = sinf(rz);
  // R = Rz * Ry * Rx (cialo -> swiat)
  R[0][0] = cz * cy; R[0][1] = cz * sy * sx - sz * cx; R[0][2] = cz * sy * cx + sz * sx;
  R[1][0] = sz * cy; R[1][1] = sz * sy * sx + cz * cx; R[1][2] = sz * sy * cx - cz * sx;
  R[2][0] = -sy;     R[2][1] = cy * sx;                R[2][2] = cy * cx;
}

struct Sample { float ax, ay, az, gx, gy, gz, dt; double t; };

struct Sim {
  std::mt19937 rng{5};
  std::normal_distribution<float> n01{0.0f, 1.0f};
  std::uniform_real_distribution<float> jit{-0.0007f, 0.0007f};
  std::vector<Sample> out;
  double t = 0;
  float z = 0, vz = 0;          // pion sztangi [m], [m/s]
  float prevR[3][3];
  bool havePrev = false;
  // bledy czujnika
  Vec accBias{0.008f, -0.006f, 0.004f};   // [g]
  Vec gyroBias{0.6f, -0.4f, 0.3f};        // [st/s]
  float accScale = 1.01f;
  // kolysanie: amplituda katow [rad] i drgania poziome [g]
  float swayAmp = 0.03f, swayAccG = 0.01f;
  // pomocnicze: zapamietane katy z poprzedniej probki
  float lastAz = 0;

  // jeden krok: przyspieszenie pionowe az_ms2 [m/s2]
  void step(float azMs2, float extraRoll) {
    float dt = 0.005f + jit(rng);
    t += dt;
    vz += azMs2 * dt;
    z += vz * dt;
    float tt = (float)t;
    // orientacja: urzadzenie bokiem do gory (os Y czujnika ~ pion) + kolysanie
    float rx = 1.5708f + swayAmp * sinf(2 * 3.14159f * 0.4f * tt) + extraRoll;
    float ry = swayAmp * 0.7f * sinf(2 * 3.14159f * 0.27f * tt + 1.0f);
    float rz = 0.2f;
    float R[3][3];
    rotMat(rx, ry, rz, R);
    // sila wlasciwa w ukladzie swiata [g]: przyspieszenie + grawitacja + drgania poziome
    Vec f{swayAccG * sinf(2 * 3.14159f * 1.3f * tt), swayAccG * cosf(2 * 3.14159f * 0.9f * tt),
          azMs2 / 9.81f + 1.0f};
    // do ukladu czujnika: R^T f
    Vec b{R[0][0] * f.x + R[1][0] * f.y + R[2][0] * f.z,
          R[0][1] * f.x + R[1][1] * f.y + R[2][1] * f.z,
          R[0][2] * f.x + R[1][2] * f.y + R[2][2] * f.z};
    // predkosc katowa z dwoch kolejnych orientacji: W = Rprev^T R ~ I + [w]dt
    Vec w{0, 0, 0};
    if (havePrev) {
      float W[3][3];
      for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
          W[i][j] = prevR[0][i] * R[0][j] + prevR[1][i] * R[1][j] + prevR[2][i] * R[2][j];
      w = {(W[2][1] - W[1][2]) / (2 * dt), (W[0][2] - W[2][0]) / (2 * dt), (W[1][0] - W[0][1]) / (2 * dt)};
    }
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) prevR[i][j] = R[i][j];
    havePrev = true;
    const float R2D = 57.29578f;
    Sample s;
    s.ax = accScale * b.x + accBias.x + 0.002f * n01(rng);
    s.ay = accScale * b.y + accBias.y + 0.002f * n01(rng);
    s.az = accScale * b.z + accBias.z + 0.002f * n01(rng);
    s.gx = w.x * R2D + gyroBias.x + 0.1f * n01(rng);
    s.gy = w.y * R2D + gyroBias.y + 0.1f * n01(rng);
    s.gz = w.z * R2D + gyroBias.z + 0.1f * n01(rng);
    s.dt = dt;
    s.t = t;
    out.push_back(s);
  }

  // stanie (z oddechem: lekkie ruchy w pionie +-breathM)
  void hold(float sec, float breathM = 0.0f) {
    double s = t, end = t + sec;
    while (t < end) {
      float w = 2 * 3.14159f * 0.5f;
      float tt = (float)(t - s);
      // ruch sinusoidalny w pionie: a = -A w^2 sin(w t), plus sprezyna, ktora
      // trzyma predkosc przy zerze (zeby nie bylo dryfu symulacji)
      float a = -breathM * w * w * sinf(w * tt) - 4.0f * vz;
      step(a, 0);
    }
  }
  // ruch o disp [m] w czasie sec, profil predkosci = pol sinusa
  // roll = obrot gryfu w trakcie ruchu [rad] (np. sztanga toczy sie na plecach)
  void move(float disp, float sec, float roll = 0.0f) {
    double s = t;
    float v0 = vz;
    while (t < s + sec) {
      float x = (float)((t - s) / sec);
      float vTarget = v0 * (1 - x) + disp * 3.14159f / (2 * sec) * sinf(3.14159f * x);
      float vNext;
      {
        float x2 = (float)((t + 0.005 - s) / sec);
        if (x2 > 1) x2 = 1;
        vNext = disp * 3.14159f / (2 * sec) * sinf(3.14159f * x2);
      }
      (void)vTarget;
      float a = (vNext - vz) / 0.005f;
      step(a, roll * sinf(3.14159f * x));
    }
    // dokladnie zero na koncu
    vz = 0;
  }
};

struct Res {
  std::vector<Rep> reps;
  std::vector<double> repT;   // kiedy pojawil sie wynik [s]
};

static Res run(Sim &s, bool fromTop) {
  LiftPipeline p;
  p.reps.quietWindow = 30;
  // kalibracja z pierwszej sekundy (urzadzenie lezy / sztanga na stojaku)
  double sx = 0, sy = 0, sz = 0, gx = 0, gy = 0, gz = 0;
  int n = 0;
  for (auto &q : s.out) {
    if (q.t > 1.0) break;
    sx += q.ax; sy += q.ay; sz += q.az; gx += q.gx; gy += q.gy; gz += q.gz; n++;
  }
  p.calibrate(sx / n, sy / n, sz / n, gx / n, gy / n, gz / n);
  p.reps.startFromTop = fromTop;
  p.reps.resetSet();
  Res r;
  for (auto &q : s.out) {
    if (q.t <= 1.0) continue;
    int k = p.process(q.ax, q.ay, q.az, q.gx, q.gy, q.gz, q.dt);
    for (int i = 0; i < k; i++) { r.reps.push_back(p.reps.reps[i]); r.repT.push_back(q.t); }
  }
  return r;
}

int main() {
  // 1) Przysiad, rozne tempo w jednej serii, krotki postoj u gory z oddechem.
  {
    Sim s;
    s.swayAmp = 0; s.swayAccG = 0; s.hold(1.5f); s.swayAmp = 0.03f; s.swayAccG = 0.01f;  // stojak (kalibracja)
    s.move(0.05f, 0.5f);        // zdjecie
    s.move(-0.05f, 0.5f);
    s.hold(4.5f, 0.003f);       // ustawienie sie
    float con[5] = {0.6f, 1.4f, 0.9f, 2.2f, 1.1f};
    float ecc[5] = {1.0f, 3.0f, 1.5f, 3.5f, 1.2f};
    std::vector<double> topT;
    for (int i = 0; i < 5; i++) {
      s.move(-0.55f, ecc[i], 0.08f);
      s.hold(0.15f);
      s.move(0.55f, con[i], -0.08f);
      topT.push_back(s.t);
      s.hold(1.2f, 0.004f);
    }
    Res r = run(s, true);
    check("tempo zmienne: liczba powtorzen", (float)r.reps.size(), 5, 0);
    for (size_t i = 0; i < r.reps.size() && i < 5; i++) {
      char nm[80];
      float want = 0.55f / con[i];
      snprintf(nm, sizeof(nm), "powt %zu: srednia predkosc (gora w %.1f s) [m/s]", i + 1, con[i]);
      check(nm, r.reps[i].meanVel, want, 0.08f * want + 0.02f);
      snprintf(nm, sizeof(nm), "powt %zu: zakres [m]", i + 1);
      check(nm, r.reps[i].rom, 0.55f, 0.06f);
      snprintf(nm, sizeof(nm), "powt %zu: opoznienie wyniku po dojsciu do gory [s]", i + 1);
      check(nm, (float)(r.repT[i] - topT[i]), 0.2f, 0.25f);
    }
  }

  // 2) Bez zatrzymania u gory (od razu kolejne zejscie) - wynik i tak na zywo.
  {
    Sim s;
    s.swayAmp = 0; s.swayAccG = 0; s.hold(1.5f); s.swayAmp = 0.03f; s.swayAccG = 0.01f;
    s.move(0.05f, 0.5f);
    s.move(-0.05f, 0.5f);
    s.hold(4.5f, 0.003f);
    float con[4] = {0.7f, 0.9f, 1.2f, 1.6f};
    std::vector<double> topT;
    for (int i = 0; i < 4; i++) {
      s.move(-0.5f, 1.2f);
      s.move(0.5f, con[i]);
      topT.push_back(s.t);
    }
    s.hold(2.0f);
    Res r = run(s, true);
    check("bez pauzy u gory: liczba powtorzen", (float)r.reps.size(), 4, 0);
    for (size_t i = 0; i < r.reps.size() && i < 4; i++) {
      char nm[80];
      float want = 0.5f / con[i];
      snprintf(nm, sizeof(nm), "bez pauzy, powt %zu: srednia [m/s]", i + 1);
      check(nm, r.reps[i].meanVel, want, 0.12f * want + 0.02f);
      snprintf(nm, sizeof(nm), "bez pauzy, powt %zu: opoznienie wyniku [s]", i + 1);
      check(nm, (float)(r.repT[i] - topT[i]), 0.15f, 0.2f);
    }
  }

  // 3) Martwy ciag (start z dolu), dluzszy postoj na dole.
  {
    Sim s;
    s.swayAmp = 0; s.swayAccG = 0; s.hold(1.5f); s.swayAmp = 0.03f; s.swayAccG = 0.01f; s.hold(4.5f);
    float con[3] = {0.8f, 1.0f, 1.5f};
    for (int i = 0; i < 3; i++) {
      s.move(0.6f, con[i]);
      s.hold(0.6f, 0.002f);
      s.move(-0.6f, 1.0f);
      s.hold(1.0f);
    }
    Res r = run(s, false);
    check("martwy ciag: liczba powtorzen", (float)r.reps.size(), 3, 0);
    for (size_t i = 0; i < r.reps.size() && i < 3; i++) {
      char nm[80];
      float want = 0.6f / con[i];
      snprintf(nm, sizeof(nm), "martwy ciag, powt %zu: srednia [m/s]", i + 1);
      check(nm, r.reps[i].meanVel, want, 0.08f * want + 0.02f);
    }
  }

  // 4) Stanie ze sztanga 15 s (oddech, kolysanie) - zero powtorzen.
  {
    Sim s;
    s.swayAmp = 0; s.swayAccG = 0; s.hold(1.5f); s.swayAmp = 0.06f; s.swayAccG = 0.02f;
    s.hold(5.0f, 0.004f);
    s.hold(15.0f, 0.012f);
    Res r = run(s, true);
    check("stanie 15 s z oddechem: liczba powtorzen", (float)r.reps.size(), 0, 0);
  }

  // 5) Mocniejsze kolysanie i oddech u gory, tempo zmienne.
  {
    Sim s;
    s.swayAmp = 0; s.swayAccG = 0; s.hold(1.5f); s.swayAmp = 0.06f; s.swayAccG = 0.02f;
    s.move(0.05f, 0.5f);
    s.move(-0.05f, 0.5f);
    s.hold(4.5f, 0.006f);
    float con[4] = {0.7f, 1.8f, 1.0f, 2.5f};
    for (int i = 0; i < 4; i++) {
      s.move(-0.5f, 2.0f, 0.1f);
      s.move(0.5f, con[i], -0.1f);
      s.hold(1.0f, 0.008f);
    }
    Res r = run(s, true);
    check("mocne kolysanie: liczba powtorzen", (float)r.reps.size(), 4, 0);
    for (size_t i = 0; i < r.reps.size() && i < 4; i++) {
      char nm[80];
      float want = 0.5f / con[i];
      snprintf(nm, sizeof(nm), "mocne kolysanie, powt %zu: srednia [m/s]", i + 1);
      check(nm, r.reps[i].meanVel, want, 0.12f * want + 0.03f);
    }
  }

  printf(fails ? "\nBLEDY: %d\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
