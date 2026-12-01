// imu_fusion.h - wyznaczanie pionu (filtr Mahony) i wykrywanie bezruchu.
//
// Czysty C++ bez zaleznosci od Arduino, zeby ten sam kod dalo sie
// skompilowac na komputerze i "odtwarzac" nagrane pliki CSV.
//
// Jednostki wejscia: akcelerometr w g, zyroskop w stopniach/s, dt w sekundach.

#pragma once
#include <math.h>

namespace liftup {

const float DEG2RAD = 0.017453292f;

// ---------------------------------------------------------------------------
// Filtr Mahony: laczy zyroskop (szybki, ale dryfuje) z akcelerometrem
// (wolny, ale zawsze wie, gdzie jest grawitacja). Wynik: orientacja plytki
// jako kwaternion q0..q3 i kierunek "do gory" zapisany w osiach plytki.
// ---------------------------------------------------------------------------
struct Mahony {
  float q0 = 1, q1 = 0, q2 = 0, q3 = 0;   // orientacja
  float ix = 0, iy = 0, iz = 0;           // czlon calkujacy (korekta dryfu zyro)
  float kp = 2.0f;                        // sila korekty z akcelerometru
  float ki = 0.0f;                        // 0 = bez czlonu calkujacego (bias liczymy osobno)

  // Kierunek "do gory" (os Z swiata) w osiach plytki.
  void upVector(float &ux, float &uy, float &uz) const {
    ux = 2.0f * (q1 * q3 - q0 * q2);
    uy = 2.0f * (q0 * q1 + q2 * q3);
    uz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  }

  // Kat przechylu plytki od poczatkowej orientacji pionu, w stopniach
  // (0 = os Z plytki skierowana do gory).
  float tiltDeg() const {
    float ux, uy, uz;
    upVector(ux, uy, uz);
    if (uz > 1) uz = 1;
    if (uz < -1) uz = -1;
    return acosf(uz) / DEG2RAD;
  }

  // ax..az w g, gx..gz w rad/s (juz po odjeciu biasu).
  // useAccel = false, gdy plytka mocno przyspiesza (akcelerometr nie
  // pokazuje wtedy czystej grawitacji i tylko by przeszkadzal).
  void update(float ax, float ay, float az,
              float gx, float gy, float gz,
              float dt, bool useAccel) {
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (useAccel && n > 0.0001f) {
      ax /= n; ay /= n; az /= n;
      float vx, vy, vz;
      upVector(vx, vy, vz);
      // blad = iloczyn wektorowy (zmierzona grawitacja x przewidywana)
      float ex = ay * vz - az * vy;
      float ey = az * vx - ax * vz;
      float ez = ax * vy - ay * vx;
      if (ki > 0) {
        ix += ki * ex * dt; iy += ki * ey * dt; iz += ki * ez * dt;
      }
      gx += kp * ex + ix;
      gy += kp * ey + iy;
      gz += kp * ez + iz;
    }
    // calkowanie kwaternionu
    gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
    float a = q0, b = q1, c = q2;
    q0 += -b * gx - c * gy - q3 * gz;
    q1 +=  a * gx + c * gz - q3 * gy;
    q2 +=  a * gy - b * gz + q3 * gx;
    q3 +=  a * gz + b * gy - c * gx;
    float qn = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 /= qn; q1 /= qn; q2 /= qn; q3 /= qn;
  }

  // Pionowe przyspieszenie liniowe w g (dodatnie = w gore, grawitacja
  // odjeta). ax..az to surowy odczyt akcelerometru w g.
  // gRef = dlugosc wektora grawitacji zmierzona w bezruchu (ok. 1.0 g;
  // tani czujnik moze pokazywac np. 1.02 g i to trzeba odjac, nie 1.0).
  float verticalAccel(float ax, float ay, float az, float gRef = 1.0f) const {
    float ux, uy, uz;
    upVector(ux, uy, uz);
    return ax * ux + ay * uy + az * uz - gRef;
  }
};

// ---------------------------------------------------------------------------
// Wykrywanie bezruchu: przez okno ok. 100 ms zyroskop prawie zero
// i akcelerometr pokazuje ok. 1 g bez drgan.
// ---------------------------------------------------------------------------
struct RestDetector {
  // Progi do dostrojenia na prawdziwych danych.
  float gyroMaxDps = 4.0f;     // max predkosc obrotu w bezruchu
  float accelTolG = 0.03f;     // max odchylka |a| od 1 g
  int windowSamples = 20;      // 20 probek = 100 ms przy 200 Hz

  float gRef = 1.0f;           // grawitacja zmierzona przy starcie
  int calmCount = 0;

  // Zwraca true, gdy plytka lezy nieruchomo od co najmniej windowSamples probek.
  bool update(float ax, float ay, float az, float gxDps, float gyDps, float gzDps) {
    float an = sqrtf(ax * ax + ay * ay + az * az);
    float gn = sqrtf(gxDps * gxDps + gyDps * gyDps + gzDps * gzDps);
    bool calm = fabsf(an - gRef) < accelTolG && gn < gyroMaxDps;
    if (calm) {
      if (calmCount < 100000) calmCount++;
    } else {
      calmCount = 0;
    }
    return calmCount >= windowSamples;
  }
};

}  // namespace liftup
