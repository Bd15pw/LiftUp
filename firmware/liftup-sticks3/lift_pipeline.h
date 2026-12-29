// lift_pipeline.h - caly tor pomiaru w trybie LIFT w jednym miejscu:
// surowa probka z czujnika -> pion (fuzja) -> pionowe przyspieszenie ->
// licznik powtorzen.
//
// Czysty C++ bez Arduino. Ten sam kod liczy na urzadzeniu i na komputerze
// (symulacja tools/test/test_lift_sim.cpp, odtwarzanie nagran
// tools/test/replay.cpp), wiec nagranie z silowni da na komputerze
// dokladnie te same wyniki co na urzadzeniu.

#pragma once
#include <math.h>
#include "imu_fusion.h"
#include "rep_detector.h"

namespace liftup {

class LiftPipeline {
 public:
  Mahony fusion;
  RestDetector rest;
  RepDetector reps;
  float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;  // st/s
  bool isStill = false;
  float lastAVert = 0;   // pionowe przyspieszenie (do podgladu) [g]

  // Kalibracja ze sredniej z ok. 1 s bezruchu.
  // ax..az [g] i gx..gz [st/s] to srednie z tego czasu.
  void calibrate(float ax, float ay, float az, float gx, float gy, float gz) {
    gyroBiasX = gx; gyroBiasY = gy; gyroBiasZ = gz;
    float gRef = sqrtf(ax * ax + ay * ay + az * az);
    rest.gRef = gRef;
    reps.gRef = gRef;
    fusion = Mahony();
    if (az < 0) { fusion.q0 = 0; fusion.q1 = 1; }
    fusion.kp = 20.0f;
    for (int k = 0; k < 400; k++) fusion.update(ax, ay, az, 0, 0, 0, 0.005f, true);
    fusion.kp = 2.0f;
    rest.calmCount = 0;
    reps.abortSegment();
  }

  // Jedna probka: ax..az [g], gx..gz [st/s] (surowe), dt [s].
  // Zwraca liczbe nowych powtorzen (w reps.reps[0..n-1]).
  int process(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
    gx -= gyroBiasX;
    gy -= gyroBiasY;
    gz -= gyroBiasZ;

    isStill = rest.update(ax, ay, az, gx, gy, gz);

    float an = sqrtf(ax * ax + ay * ay + az * az);
    bool accelOk = fabsf(an - rest.gRef) < 0.15f;
    fusion.kp = isStill ? 5.0f : 0.5f;
    fusion.update(ax, ay, az, gx * DEG2RAD, gy * DEG2RAD, gz * DEG2RAD, dt, accelOk);
    // dzielimy przez gRef: poprawka bledu skali czujnika (np. 1,01 g w spoczynku)
    float aVert = fusion.verticalAccel(ax, ay, az, rest.gRef) / rest.gRef;  // g

    if (isStill) {
      // W bezruchu powoli douczamy bias zyroskopu i grawitacje.
      gyroBiasX += 0.01f * gx;
      gyroBiasY += 0.01f * gy;
      gyroBiasZ += 0.01f * gz;
      rest.gRef += 0.002f * (an - rest.gRef);
      reps.gRef = rest.gRef;
    }
    lastAVert = aVert;
    float gn = sqrtf(gx * gx + gy * gy + gz * gz);
    return reps.update(aVert, an, gn, dt);
  }
};

}  // namespace liftup
