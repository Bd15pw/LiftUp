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
//
// Od wersji 4: druga metoda - PREDKOSC ODBICIA (klasa JumpTakeoff nizej).
// Urzadzenie na pasie (biodro, blisko srodka ciezkosci). Od spokojnego
// stania calkujemy pionowe przyspieszenie (pion z zyroskopu) az do
// oderwania: h = v^2 / (2 g). Tak licza platformy dynamometryczne. Wynik nie
// zalezy od sposobu ladowania (ugiete kolana, ladowanie na skrzyni).
// Na kostce ta metoda nie dziala (kostka rusza sie inaczej niz cialo),
// tam zostaje czas lotu.
//
// Poprawka z pierwszego testu (2026-12-17, wyniki ok. 20 cm za nisko):
// na kostce ruch nog w locie (podkurczenie przed ladowaniem) wygladal jak
// ladowanie i lot konczyl sie za wczesnie. Teraz ladowanie jest
// potwierdzane dopiero po 0,15 s bez powrotu "niewazkosci", a krotsze
// powroty (20 ms) przedluzaja lot.

#pragma once
#include <math.h>
#include <stdint.h>

namespace liftup {

struct Jump {
  uint16_t number;     // numer skoku w serii
  float heightM;       // wysokosc [m]
  float flightS;       // czas lotu [s]
  float contactS;      // czas kontaktu z ziemia przed skokiem [s] (0 = nieznany; do RSI)
  float hFlightM;      // wysokosc z czasu lotu [m]
  float hTakeoffM;     // wysokosc z predkosci odbicia [m] (0 = brak, np. bez spokojnego stania)
  float vTakeoff;      // predkosc odbicia [m/s] (0 = brak)
};

// ---------------------------------------------------------------------------
// Predkosc odbicia (urzadzenie na pasie). Czysty C++.
// ---------------------------------------------------------------------------
class JumpTakeoff {
 public:
  float stillAccG = 0.04f;     // spokojne stanie: | |a| - g | ponizej [g]
  float stillGyroDps = 12.0f;  // i obrot ponizej [st/s]
  float stillS = 0.4f;         // tyle spokoju = punkt startowy (v = 0) [s]
  float takeoffG = 0.10f;      // |a| ponizej = juz w powietrzu [g]
  // Na biodrze w locie |a| nie zawsze spada do 0,1 g (podkurczenie nog przy
  // skoku na skrzynie obraca miednice, pas lekko podskakuje). Wtedy bierzemy
  // najnizszy punkt |a| po przejsciu ponizej candG (test 2026-12-29: skrzynia
  // 30 cm, wyniki 18 i 7 cm - drugi to juz czas lotu, bo odbicie nie zostalo
  // zlapane).
  float candG = 0.45f;
  float candMaxS = 0.10f;      // tyle po przejsciu ponizej candG szukamy minimum [s]
  float minVUp = 0.8f;         // oderwanie tylko przy predkosci w gore [m/s]
                               // (zamach rekami przed skokiem daje ok. 0,5)
  float maxMoveS = 3.0f;       // od spokoju do oderwania max [s] (dryf)

  float v = 0;                 // biezaca pionowa predkosc [m/s]
  bool tracking = false;       // od ostatniego spokoju (v liczone)
  bool captured = false;       // zapisano predkosc oderwania
  float vTakeoff = 0;          // [m/s]
  double takeoffT = 0;         // kiedy [s]

  // ax..az [g], gx..gz [st/s] surowe, dt [s], t = czas [s]
  void update(float ax, float ay, float az, float gx, float gy, float gz, float dt, double t) {
    float an = sqrtf(ax * ax + ay * ay + az * az);
    float gn = sqrtf(gx * gx + gy * gy + gz * gz);
    bool still = fabsf(an - g0_) < stillAccG && gn < stillGyroDps && an > 0.5f;
    stillRun_ = still ? stillRun_ + dt : 0;
    if (still) {
      // pion = srednia z akcelerometru, zero predkosci, bias zyroskopu
      float k = stillRun_ < 0.05f ? 1.0f : 0.05f;
      sx_ += k * (ax - sx_); sy_ += k * (ay - sy_); sz_ += k * (az - sz_);
      bx_ += 0.02f * (gx - bx_); by_ += 0.02f * (gy - by_); bz_ += 0.02f * (gz - bz_);
      if (stillRun_ >= stillS) {
        float n = sqrtf(sx_ * sx_ + sy_ * sy_ + sz_ * sz_);
        if (n > 0.5f) {
          ux_ = sx_ / n; uy_ = sy_ / n; uz_ = sz_ / n;
          g0_ = n;
          v = 0;
          tracking = true;
          moveT_ = 0;
          captured = false;
          inAir_ = false;
          cand_ = false;
        }
      }
      prevAn_ = an;
      return;
    }
    if (!tracking) { prevAn_ = an; return; }
    // obrot pionu (wektor staly w swiecie, czujnik sie obraca): du/dt = u x w
    const float D2R = 0.017453292f;
    float wx = (gx - bx_) * D2R, wy = (gy - by_) * D2R, wz = (gz - bz_) * D2R;
    float nx = ux_ + (uy_ * wz - uz_ * wy) * dt;
    float ny = uy_ + (uz_ * wx - ux_ * wz) * dt;
    float nz = uz_ + (ux_ * wy - uy_ * wx) * dt;
    float nn = sqrtf(nx * nx + ny * ny + nz * nz);
    ux_ = nx / nn; uy_ = ny / nn; uz_ = nz / nn;
    // dzielimy przez g0: tani czujnik moze pokazywac np. 1,012 g w spoczynku,
    // to samo przeklamanie skali poprawiamy w ruchu
    float aVert = (ax * ux_ + ay * uy_ + az * uz_) / g0_ - 1.0f;   // [g]
    float vPrev = v;
    v += aVert * 9.81f * dt;
    moveT_ += dt;
    if (moveT_ > maxMoveS) { tracking = false; return; }
    // oderwanie: |a| przechodzi ponizej takeoffG (interpolacja w probce)
    // (tylko przy ruchu w gore - w czasie szybkiego zejscia w dol |a| tez
    // spada, ale predkosc jest wtedy ujemna)
    if (!inAir_ && !cand_ && an < candG && prevAn_ >= candG && v > minVUp) {
      // poczatek konca odbicia: szukamy najnizszego |a|
      cand_ = true;
      candT_ = t;
      candMinA_ = an; candMinV_ = v; candMinT_ = t;
    } else if (cand_ && !inAir_ && an >= takeoffG) {
      if (an < candMinA_) { candMinA_ = an; candMinV_ = v; candMinT_ = t; }
      // minimum minelo (|a| wyraznie rosnie) albo za dlugo: oderwanie w minimum
      if (an > candMinA_ + 0.05f || t - candT_ > candMaxS) {
        // |a| przestalo spadac = to juz lot (tylko "podloga" nie jest zerem),
        // wiec bez doliczania reszty odbicia
        vTakeoff = candMinV_;
        takeoffT = candMinT_;
        inAir_ = true;
        captured = true;
        tracking = false;
        cand_ = false;
        prevAn_ = an;
        return;
      }
    }
    if (!inAir_ && an < takeoffG && prevAn_ >= takeoffG && v > minVUp) {
      inAir_ = true;
      cand_ = false;
      float f = (prevAn_ != an) ? (prevAn_ - takeoffG) / (prevAn_ - an) : 1.0f;
      if (f < 0) f = 0;
      if (f > 1) f = 1;
      vTakeoff = vPrev + f * (v - vPrev);
      takeoffT = t - dt + f * dt;
      // Od progu do pelnego oderwania (|a| = 0) zostaje chwila, w ktorej
      // cialo jeszcze zwalnia. Szacujemy ja z tempa spadku |a|.
      float slope = (prevAn_ - an) / dt;           // [g/s]
      if (slope > 1.0f) {
        float tRem = takeoffG / slope;
        if (tRem > 0.03f) tRem = 0.03f;
        vTakeoff -= 9.81f * (1.0f - 0.5f * takeoffG) * tRem;
        takeoffT += tRem;
      }
      captured = true;
      tracking = false;   // dalej juz nie potrzeba (czekamy na kolejny spokoj)
    }
    prevAn_ = an;
  }

 private:
  float g0_ = 1.0f;
  float sx_ = 0, sy_ = 0, sz_ = 1;
  float bx_ = 0, by_ = 0, bz_ = 0;
  float ux_ = 0, uy_ = 0, uz_ = 1;
  float stillRun_ = 0, moveT_ = 0;
  float prevAn_ = 1.0f;
  bool inAir_ = false;
  bool cand_ = false;
  double candT_ = 0, candMinT_ = 0;
  float candMinA_ = 1, candMinV_ = 0;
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
  float confirmS = 0.15f;       // tyle czasu po uderzeniu bez lotu = ladowanie [s]
  int backToFlightN = 4;        // tyle probek (ok. 20 ms) z |a| < flightG po uderzeniu = lot trwa
  float cooldownS = 0.3f;       // po ladowaniu ignorujemy tyle czasu [s]
  float maxContactS = 1.0f;     // dluzszy kontakt = to nie byl skok z odbicia
  // Gdzie jest urzadzenie: true = pas (biodro) - wynik z predkosci odbicia,
  // gdy jest; false = kostka - wynik z czasu lotu.
  bool onBelt = true;
  // Na pasie ladowanie jest miekkie (kolana amortyzuja): szczyt |a| na
  // biodrze bywa tylko 1,4-1,8 g i narasta ok. 0,1 s. Dlatego inne progi.
  // (Test 2026-12-29: z progami z kostki kazdy skok na pasie byl
  // odrzucany jako "za dlugi" - ladowanie nie zostalo wykryte.)
  float beltLandPeakG = 1.3f;
  float beltLandWindowS = 0.25f;
  JumpTakeoff takeoff;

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

  // Pelna probka (z zyroskopem): ax..az [g], gx..gz [st/s], dt [s].
  bool updateFull(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
    takeoff.update(ax, ay, az, gx, gy, gz, dt, t_ + dt);
    return update(sqrtf(ax * ax + ay * ay + az * az), dt);
  }

  // Jedna probka. accNormG = |a| [g], dt = czas od poprzedniej probki [s].
  // Zwraca true, gdy zakonczyl sie poprawny skok (wynik w last).
  bool update(float accNormG, float dt) {
    t_ += dt;
    bool result = false;

    switch (state) {
      case 0: {  // na ziemi
        if (accNormG > pushG) lastPushT_ = t_;
        if (t_ < cooldownUntil_) break;
        // (Wykrywanie lotu celowo NIE zalezy od liczonej predkosci: gdyby
        // predkosc byla zle policzona, skoki znikalyby bez sladu.)
        if (accNormG < flightG && prevA_ >= flightG &&
            t_ - lastPushT_ < pushWindowS) {
          // oderwanie: dokladny moment przeciecia progu (interpolacja)
          takeoffT_ = crossTime(prevA_, accNormG, flightG, dt);
          state = 1;
          lowTime_ = 0;
          flightTime_ = 0;
        }
        break;
      }

      case 1:  // w powietrzu
        flightTime_ = t_ - takeoffT_;
        if (accNormG < flightG) lowTime_ += dt;
        if (accNormG > landOnsetG && prevA_ <= landOnsetG) {
          landT_ = crossTime(prevA_, accNormG, landOnsetG, dt);
          if (onBelt && landT_ - takeoffT_ < minFlightS) {
            // Na pasie: szybkie zejscie w dol przed skokiem daje |a| ponizej
            // progu przez ok. 0,1-0,15 s (test 2026-12-29: "za krotki 127 ms").
            // To nie lot - wracamy na ziemie od razu, bez przerwy i bez
            // komunikatu, zeby zlapac prawdziwe oderwanie chwile pozniej.
            state = 0;
            break;
          }
          state = 2;
          minSinceLand_ = accNormG;
        }
        if (flightTime_ > maxFlightS) abort();
        break;

      case 2: {  // poczatek ladowania - czekamy na uderzenie
        float peakG = onBelt ? beltLandPeakG : landPeakG;
        float window = onBelt ? beltLandWindowS : landPeakWindowS;
        if (landT_ - takeoffT_ < minFlightS && accNormG > landPeakG) {
          // "lot" krotszy niz minimum i mocne uderzenie: to nie byl lot,
          // tylko gleboki spadek |a| przy szybkim zejsciu w dol przed
          // skokiem. Wracamy na ziemie bez komunikatu o bledzie.
          state = 0;
          break;
        }
        if (accNormG < minSinceLand_) minSinceLand_ = accNormG;
        if (accNormG > peakG) {
          state = 3;
          peakT_ = t_;
          lowRun_ = 0;
        } else if (t_ - landT_ > window) {
          if (landT_ - takeoffT_ < minFlightS) { state = 0; break; }   // jw.
          if (onBelt && minSinceLand_ > 0.6f) {
            // Bardzo miekkie ladowanie bez wyraznego uderzenia, ale cialo
            // przez caly czas jest podparte (brak niewazkosci) - to ladowanie.
            result = finishJump();
            break;
          }
          // to nie bylo ladowanie (np. ruch nogi w locie) - lecimy dalej
          state = 1;
          if (t_ - takeoffT_ > maxFlightS) abort();
        }
        break;
      }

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
  float minSinceLand_ = 1.0f;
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
    if (lowTime_ < minLowFraction * flight) {
      // Na pasie krotki "lot" z malym udzialem niewazkosci to ruch przed
      // skokiem (zamach, zejscie w dol), nie skok: bez komunikatu i bez
      // przerwy, zeby prawdziwe oderwanie chwile pozniej bylo zlapane.
      if (onBelt && flight < 0.25f) { cooldownUntil_ = 0; lastLandT_ = prevLand; return false; }
      reject(REJ_NOT_FREEFALL, flight);
      return false;
    }
    last.number = ++jumpTotal;
    last.flightS = flight;
    last.hFlightM = 9.81f * flight * flight / 8.0f;
    // predkosc odbicia: tylko gdy zapisana przy TYM oderwaniu
    last.vTakeoff = 0;
    last.hTakeoffM = 0;
    if (takeoff.captured && fabs(takeoff.takeoffT - takeoffT_) < 0.08) {
      float vt = takeoff.vTakeoff;
      if (vt > 0.8f && vt < 4.5f) {
        last.vTakeoff = vt;
        last.hTakeoffM = vt * vt / (2 * 9.81f);
      }
    }
    takeoff.captured = false;
    last.heightM = (onBelt && last.hTakeoffM > 0) ? last.hTakeoffM : last.hFlightM;
    float contact = (float)(takeoffT_ - prevLand);
    last.contactS = (contact > 0 && contact < maxContactS) ? contact : 0;
    return true;
  }
};

}  // namespace liftup
