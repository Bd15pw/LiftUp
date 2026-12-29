// Odtwarzanie nagrania z urzadzenia (komenda DUMP) na komputerze, tym
// samym kodem, ktory liczy na urzadzeniu. Sluzy do strojenia progow bez
// wgrywania firmware za kazdym razem.
//
// Kompilacja (z glownego folderu projektu):
//   g++ -O2 -I firmware/liftup-sticks3 tools/test/replay.cpp -o /tmp/replay
// Uzycie:
//   /tmp/replay nagranie.csv            (start serii z gory, pas)
//   /tmp/replay nagranie.csv --dol      (start z dolu: martwy ciag itp.)
//   /tmp/replay nagranie.csv --kostka   (JUMP: urzadzenie na kostce)
//   /tmp/replay nagranie.csv --hold 4   (sekundy spokoju przed startem)
//   /tmp/replay nagranie.csv --v        (dodatkowo kazdy odcinek ruchu)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "lift_pipeline.h"
#include "jump_detector.h"
#include "raw_recorder.h"

using namespace liftup;

int main(int argc, char **argv) {
  if (argc < 2) {
    printf("Uzycie: replay <nagranie.csv> [--dol] [--kostka] [--hold s] [--v]\n");
    return 1;
  }
  bool fromTop = true, belt = true, verbose = false;
  float hold = 4.0f;
  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "--dol")) fromTop = false;
    else if (!strcmp(argv[i], "--kostka")) belt = false;
    else if (!strcmp(argv[i], "--v")) verbose = true;
    else if (!strcmp(argv[i], "--hold") && i + 1 < argc) hold = (float)atof(argv[++i]);
  }
  FILE *f = fopen(argv[1], "r");
  if (!f) { printf("Nie moge otworzyc %s\n", argv[1]); return 1; }

  static LiftPipeline lift;
  lift.reps.quietWindow = 30;
  lift.reps.startFromTop = fromTop;
  lift.reps.holdS = hold;
  lift.reps.resetSet();
  JumpDetector jumps;
  jumps.onBelt = belt;
  bool calibrated = false;
  double t = 0;
  int devReps = 0, devJumps = 0, myReps = 0, myJumps = 0;
  uint16_t segEnded = 0;
  char line[256];
  while (fgets(line, sizeof(line), f)) {
    if (line[0] == '#' || line[0] == 'd' || line[0] == '\n') continue;
    float dtMs, ax, ay, az, gx, gy, gz;
    unsigned flags;
    if (sscanf(line, "%f,%f,%f,%f,%f,%f,%f,%u", &dtMs, &ax, &ay, &az, &gx, &gy, &gz, &flags) != 8)
      continue;
    float dt = dtMs * 0.001f;
    if (flags & REC_EV_CAL && dt == 0) {
      lift.calibrate(ax, ay, az, gx, gy, gz);
      lift.reps.resetSet();
      calibrated = true;
      printf("%8.2f s  kalibracja (g = %.4f)\n", t, sqrtf(ax * ax + ay * ay + az * az));
      continue;
    }
    t += dt;
    if (flags & REC_EV_NEWSET) {
      lift.reps.resetSet();
      jumps.resetSet();
      printf("%8.2f s  --- nowa seria ---\n", t);
    }
    if (flags & REC_EV_GAP) lift.reps.abortSegment();
    if (flags & REC_EV_REP) devReps++;
    if (flags & REC_EV_JUMP) devJumps++;

    if (flags & REC_MODE_LIFT) {
      if (!calibrated) continue;
      int n = lift.process(ax, ay, az, gx, gy, gz, dt);
      if (lift.reps.justArmed) printf("%8.2f s  GOTOWE\n", t);
      if (verbose && lift.reps.segEnded != segEnded) {
        printf("%8.2f s    koniec odcinka (korekta dryfu %+.2f m/s, blad pionu %+.4f g)\n", t,
               lift.reps.lastDrift, lift.reps.aBias);
      }
      segEnded = lift.reps.segEnded;
      for (int k = 0; k < n; k++) {
        const Rep &r = lift.reps.reps[k];
        myReps++;
        printf("%8.2f s  POWT %2u  srednia %.2f m/s  szczyt %.2f  zakres %.0f cm  tempo %.1f-%.1f-%.1f s%s\n",
               t, r.number, r.meanVel, r.peakVel, r.rom * 100, r.eccS, r.pauseS, r.duration,
               (r.flags & REP_FLAG_BIG_DRIFT) ? "  (duzy dryf)" : "");
      }
    } else if (flags & REC_MODE_JUMP) {
      if (jumps.updateFull(ax, ay, az, gx, gy, gz, dt)) {
        const Jump &j = jumps.last;
        myJumps++;
        printf("%8.2f s  SKOK %2u  wynik %.1f cm | z lotu %.1f cm (lot %.0f ms) | z odbicia %.1f cm (v %.2f m/s)\n",
               t, j.number, j.heightM * 100, j.hFlightM * 100, j.flightS * 1000, j.hTakeoffM * 100,
               j.vTakeoff);
      }
    }
  }
  fclose(f);
  printf("\nNagranie: %.1f s. Powtorzenia: %d (urzadzenie: %d). Skoki: %d (urzadzenie: %d).\n", t,
         myReps, devReps, myJumps, devJumps);
  return 0;
}
