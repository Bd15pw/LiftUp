// jump_detector.h - wysokosc skoku z czasu lotu (tryb JUMP).
//
// Czysty C++ bez Arduino: ten sam kod dziala na urzadzeniu i na komputerze
// (test w tools/test/test_jump.cpp).
//
// Urzadzenie jest przyczepione na stale do kostki albo sznurowadel.
// Akcelerometr mierzy sile, ktora dziala na urzadzenie (bez grawitacji):
//  - stojac na ziemi:  |a| ok. 1 g,
//  - odbicie:          |a| duzo powyzej 1 g,
//  - w locie:          |a| blisko 0 g (spadek swobodny, "niewazkosc"),
//  - ladowanie:        krotki, bardzo mocny impuls (czesto kilka g).
//
// Uwaga: w locie nogi tez sie ruszaja (zamach, podkurczenie), co na kostce
// daje impulsy nawet 2-3 g. Dlatego "ladowanie" jest potwierdzane dopiero,
// gdy po uderzeniu przez chwile nie ma juz lotu (|a| nie wraca blisko 0 g).
// Jesli wraca - to byl ruch nogi w powietrzu i lot trwa dalej.
//
// Czas lotu t = od oderwania (|a| spada ponizej progu) do ladowania
// (|a| rosnie powyzej progu i zaraz potem jest uderzenie).
// Wysokosc skoku: h = g * t^2 / 8  (ta sama metoda co maty do skokow).
//
// Wazne dla dokladnosci: laduj na prostych nogach, na palcach, tak jak sie
// odbijasz. Ugiecie kolan przed dotknieciem ziemi wydluza lot i zawyza wynik
// (tak samo jest na matach i fotokomorkach).

#pragma once
#include <math.h>
#include <stdint.h>

namespace liftup {

struct Jump {
  uint16_t number;     // numer skoku w serii
  float heightM;       // wysokosc [m]
  float flightS;       // czas lotu [s]
  float contactS;      // czas kontaktu z ziemia przed skokiem [s] (0 = nieznany; do RSI)
};

class JumpDetector {
 public:
  // --- Parametry (do strojenia na nagraniach RAW) ---
  float flightG = 0.45f;        // ponizej tego |a| uznajemy lot [g]
  float landOnsetG = 0.8f;      // poczatek ladowania: |a| rosnie powyzej [g]
  float landPeakG = 2.0f;       // uderzenie przy ladowaniu musi przekroczyc [g]
  float landPeakWindowS = 0.06f;// w tym czasie od poczatku ladowania [s]
  float pushG = 1.25f;          // odbicie przed lotem musi przekroczyc [g]
  float pushWindowS = 0.6f;     // w tym czasie przed oderwaniem [s]
  float minFlightS = 0.15f;     // ok. 3 cm
  float maxFlightS = 1.0f;      // ok. 120 cm
  float minLowFraction = 0.5f;  // jaka czesc lotu musi byc ponizej flightG
  float confirmS = 0.10f;       // tyle czasu po uderzeniu bez lotu = ladowanie [s]
  int backToFlightN = 6;        // tyle probek (ok. 30 ms) z |a| < flightG po uderzeniu = lot trwa
  float cooldownS = 0.3f;       // po ladowaniu ignorujemy tyle czasu [s]
  float maxContactS = 1.0f;     // dluzszy kontakt = to nie byl skok z odbicia

  uint16_t jumpTotal = 0;
  Jump last = {0, 0, 0, 0};

  // Stan do podgladu: 0 = na ziemi, 1 = w powietrzu, 2 = ladowanie?,
  // 3 = potwierdzanie ladowania
  int state = 0;

  // Diagnostyka: ostatni odrzucony skok (do wyswietlenia na ekranie)
  enum Reject { REJ_NONE = 0, REJ_SHORT, REJ_LONG, REJ_NOT_FREEFALL };
  Reject lastReject = REJ_NONE;
  float rejectFlightS = 0;      // czas lotu odrzuconego skoku [s]
  float rejectLowPct = 0;       // jaka czesc lotu byla "niewazka" [%]
  uint16_t rejectCount = 0;

  void resetSet() { jumpTotal = 0; }

  // Jedna probka. accNormG = |a| [g], dt = czas od poprzedniej probki [s].
  // Zwraca true, gdy zakonczyl sie poprawny skok (wynik w last).
  bool update(float accNormG, float dt) {
    t_ += dt;
    bool result = false;

    switch (state) {
      case 0:  // na ziemi
        if (accNormG > pushG) lastPushT_ = t_;
        if (t_ < cooldownUntil_) break;
        if (accNormG < flightG && prevA_ >= flightG &&
            t_ - lastPushT_ < pushWindowS) {
          // oderwanie: dokladny moment przeciecia progu (interpolacja)
          takeoffT_ = crossTime(prevA_, accNormG, flightG, dt);
          state = 1;
          lowTime_ = 0;
          flightTime_ = 0;
        }
        break;

      case 1:  // w powietrzu
        flightTime_ = t_ - takeoffT_;
        if (accNormG < flightG) lowTime_ += dt;
        if (accNormG > landOnsetG && prevA_ <= landOnsetG) {
          landT_ = crossTime(prevA_, accNormG, landOnsetG, dt);
          state = 2;
        }
        if (flightTime_ > maxFlightS) abort();
        break;

      case 2:  // poczatek ladowania - czekamy na uderzenie
        if (accNormG > landPeakG) {
          state = 3;
          peakT_ = t_;
          lowRun_ = 0;
        } else if (t_ - landT_ > landPeakWindowS) {
          // to nie bylo ladowanie (np. ruch nogi w locie) - lecimy dalej
          state = 1;
          if (t_ - takeoffT_ > maxFlightS) abort();
        }
        break;

      case 3:  // bylo uderzenie - ladowanie czy ruch nogi w locie?
        lowRun_ = (accNormG < flightG) ? lowRun_ + 1 : 0;
        if (lowRun_ >= backToFlightN) {
          // znow niewazkosc: to byl ruch nogi, lot trwa dalej
          state = 1;
          lowTime_ += lowRun_ * dt;
          if (t_ - takeoffT_ > maxFlightS) abort();
        } else if (t_ - peakT_ >= confirmS) {
          result = finishJump();
        }
        break;
    }
    prevA_ = accNormG;
    return result;
  }

 private:
  double t_ = 0;
  double lastPushT_ = -100;
  double takeoffT_ = 0, landT_ = 0;
  double lastLandT_ = -100;
  double peakT_ = 0;
  int lowRun_ = 0;
  double cooldownUntil_ = 0;
  float prevA_ = 1.0f;
  float lowTime_ = 0;
  float flightTime_ = 0;

  // Czas przeciecia progu miedzy poprzednia a biezaca probka.
  double crossTime(float a0, float a1, float thr, float dt) const {
    float f = (a1 != a0) ? (thr - a0) / (a1 - a0) : 1.0f;
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    return t_ - dt + f * dt;
  }

  void abort() {
    reject(REJ_LONG, (float)(t_ - takeoffT_));
    state = 0;
    cooldownUntil_ = t_ + cooldownS;
  }

  void reject(Reject r, float flight) {
    lastReject = r;
    rejectFlightS = flight;
    rejectLowPct = flight > 0 ? 100.0f * lowTime_ / flight : 0;
    rejectCount++;
  }

  bool finishJump() {
    state = 0;
    cooldownUntil_ = t_ + cooldownS;
    float flight = (float)(landT_ - takeoffT_);
    double prevLand = lastLandT_;
    lastLandT_ = landT_;
    if (flight < minFlightS) { reject(REJ_SHORT, flight); return false; }
    if (flight > maxFlightS) { reject(REJ_LONG, flight); return false; }
    if (lowTime_ < minLowFraction * flight) { reject(REJ_NOT_FREEFALL, flight); return false; }
    last.number = ++jumpTotal;
    last.flightS = flight;
    last.heightM = 9.81f * flight * flight / 8.0f;
    float contact = (float)(takeoffT_ - prevLand);
    last.contactS = (contact > 0 && contact < maxContactS) ? contact : 0;
    return true;
  }
};

}  // namespace liftup
