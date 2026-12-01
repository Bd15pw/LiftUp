// Test na komputerze: g++ -O2 -I../../firmware/liftup-firmware test_fusion.cpp -o test_fusion && ./test_fusion
// Symuluje obrot plytki i ruch w gore, sprawdza, czy pion i predkosc sie zgadzaja.
#include <cstdio>
#include <cmath>
#include "imu_fusion.h"
using namespace liftup;

static int fails = 0;
static void check(bool ok, const char *msg, float val) {
  printf("%s %-48s %.4f\n", ok ? "OK  " : "FAIL", msg, val);
  if (!ok) fails++;
}

int main() {
  const float dt = 0.005f;
  // 1) Obrot o 90 st wokol osi X (1 s), potem bezruch. Grawitacja w osiach plytki
  //    przechodzi z +Z na +Y. Przyspieszenie pionowe powinno zostac ~0.
  {
    Mahony f; RestDetector r;
    for (int i = 0; i < 200; i++) f.update(0, 0, 1, 0, 0, 0, dt, true);
    float maxErr = 0, ang = 0;
    for (int i = 0; i < 200; i++) {
      ang += 90.0f * dt;                       // st
      float a = ang * DEG2RAD;
      float ax = 0, ay = sinf(a), az = cosf(a);
      bool still = r.update(ax, ay, az, 90, 0, 0);
      f.kp = still ? 5 : 0.5f;
      f.update(ax, ay, az, 90 * DEG2RAD, 0, 0, dt, true);
      float e = fabsf(f.verticalAccel(ax, ay, az));
      if (e > maxErr) maxErr = e;
    }
    check(fabsf(f.tiltDeg() - 90) < 2, "obrot 90 st: przechyl [st]", f.tiltDeg());
    check(maxErr < 0.01f, "obrot 90 st: max blad a_pion [g]", maxErr);
  }
  // 2) Plytka bokiem (grawitacja na osi X), ruch w gore: 0.5 s przyspieszenie
  //    +0.2 g, 0.5 s hamowanie -0.2 g. Szczyt v = 0.2*9.81*0.5 = 0.98 m/s, na koncu 0.
  {
    Mahony f; RestDetector r;
    for (int i = 0; i < 400; i++) f.update(1, 0, 0, 0, 0, 0, dt, true);
    float v = 0, vmax = 0;
    for (int i = 0; i < 200; i++) {
      float acc = (i < 100) ? 0.2f : -0.2f;
      float ax = 1 + acc;
      bool still = r.update(ax, 0, 0, 0, 0, 0);
      bool accelOk = fabsf(ax - 1) < 0.15f;
      f.kp = still ? 5 : 0.5f;
      f.update(ax, 0, 0, 0, 0, 0, dt, accelOk);
      if (!still) v += f.verticalAccel(ax, 0, 0) * 9.81f * dt;
      if (v > vmax) vmax = v;
    }
    check(fabsf(vmax - 0.981f) < 0.03f, "ruch w gore bokiem: szczyt v [m/s]", vmax);
    check(fabsf(v) < 0.03f, "ruch w gore bokiem: v na koncu [m/s]", v);
  }
  // 3) Detektor bezruchu: drgania 0.05 g = ruch, cisza = bezruch po 100 ms.
  {
    RestDetector r; bool s = false;
    for (int i = 0; i < 30; i++) s = r.update(0, 0, 1.0f + ((i % 2) ? 0.05f : -0.05f), 0, 0, 0);
    check(!s, "drgania 0.05 g -> brak bezruchu", s);
    for (int i = 0; i < 19; i++) s = r.update(0, 0, 1, 0.5f, 0, 0);
    check(!s, "19 probek ciszy -> jeszcze nie", s);
    s = r.update(0, 0, 1, 0.5f, 0, 0);
    check(s, "20 probek ciszy -> bezruch", s);
  }
  // 4) Do gory nogami (az = -1) z obrotem startowym 180 st.
  {
    Mahony f; f.q0 = 0; f.q1 = 1;
    for (int i = 0; i < 400; i++) f.update(0.1f, 0, -0.995f, 0, 0, 0, dt, true);
    check(fabsf(f.verticalAccel(0.1f, 0, -0.995f, sqrtf(0.01f + 0.995f*0.995f))) < 0.002f,
          "do gory nogami: a_pion w bezruchu [g]", f.verticalAccel(0.1f, 0, -0.995f));
  }
  printf(fails ? "\n%d test(y) nie przeszly\n" : "\nWszystko OK\n", fails);
  return fails ? 1 : 0;
}
