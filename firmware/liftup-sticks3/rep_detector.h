// rep_detector.h - wykrywanie powtorzen i pomiar fazy w gore (krok 2).
//
// Czysty C++ bez Arduino: ten sam kod dziala na plytce i na komputerze
// (testy w tools/test/, odtwarzanie nagran CSV).
//
// Idea:
//  1. "Cisza" = przez ok. 150 ms zyroskop prawie stoi i akcelerometr nie drga.
//     Tak wyglada sztanga na stojaku, w zablokowaniu u gory, stos na dole.
//  2. Odcinek ruchu = wszystko miedzy dwiema ciszami. Zbieramy pionowe
//     przyspieszenie z calego odcinka.
//  3. Na koncu odcinka calkujemy przyspieszenie do predkosci. Predkosc na
//     koncu MUSI wynosic 0 (ciezar stoi), wiec to, co zostalo, jest dryfem.
//     Odejmujemy go liniowo w czasie (korekta dryfu).
//  4. Faza robocza = kazdy fragment, w ktorym ciezar jedzie w gore
//     (predkosc > 0) o co najmniej minRomM. Dla kazdego liczymy srednia
//     predkosc (droga / czas), szczytowa predkosc, zakres ruchu i czas.
//
// Wynik powtorzenia pojawia sie, gdy ciezar sie zatrzyma (ok. 0,15 s po
// zatrzymaniu). Powtorzenia bez zadnej pauzy (touch-and-go) pojawia sie
// razem po zatrzymaniu ciezaru.
//
// Start serii (od wersji algorytmu 3):
//  5. Po "nowej serii" urzadzenie czeka, az ustawisz sie w pozycji startowej
//     i postoisz spokojnie holdS sekund (domyslnie 4 s). Dopiero wtedy jest
//     "GOTOWE" (sygnal) i liczy powtorzenia. Ruchy wczesniej (zdejmowanie
//     sztangi ze stojaka, wyjscie) sa pomijane.
//  6. Start z gory (przysiad, wyciskanie): w trybie startFromTop najpierw
//     musi byc gotowosc PO jakims ruchu (zdjecie ze stojaka), a powtorzenie
//     liczy sie tylko wtedy, gdy przed faza w gore byla faza w dol o zakresie
//     co najmniej minRomM. Dodatkowa ochrona: samo zdjecie sztangi nie ma
//     fazy w dol, wiec nigdy nie bedzie powtorzeniem.
//     Start z dolu (martwy ciag, wyciag, zarzut): gotowe po holdS spokoju,
//     faza w dol przed powtorzeniem nie jest wymagana.
//  7. Tempo: dla kazdego powtorzenia czas fazy w dol (ekscentryczna), pauzy
//     na dole i fazy w gore (koncentryczna). Czas pod napieciem = suma.

#pragma once
#include <math.h>
#include <stdint.h>

namespace liftup {

struct Rep {
  uint16_t number;     // numer powtorzenia w serii
  float meanVel;       // srednia predkosc fazy w gore [m/s]
  float peakVel;       // szczytowa predkosc [m/s]
  float rom;           // zakres ruchu w gore [m]
  float duration;      // czas fazy w gore (koncentrycznej) [s]
  float eccS;          // czas fazy w dol przed tym powtorzeniem [s] (0 = brak)
  float pauseS;        // pauza miedzy faza w dol a w gore [s]
  uint8_t flags;       // REP_FLAG_*
};

const uint8_t REP_FLAG_BIG_DRIFT = 0x01;  // duza korekta dryfu - wynik mniej pewny

class RepDetector {
 public:
  // --- Parametry (do strojenia na nagraniach RAW) ---
  float gRef = 1.0f;               // grawitacja zmierzona w bezruchu [g]
  int quietWindow = 32;            // okno ciszy w probkach (ok. 150-200 ms)
  float quietAccelStdG = 0.015f;   // max drgania |a| w ciszy [g]
  float quietGyroDps = 15.0f;      // max obrot w ciszy [st/s]
  float quietMeanTolG = 0.05f;     // max odchylka sredniego |a| od gRef [g]
  float vStart = 0.05f;            // od tej predkosci uznajemy ruch w gore [m/s]
  float vEdge = 0.03f;             // poczatek/koniec fazy w gore [m/s]; nizsze
                                   // wartosci to juz szum przy zatrzymaniu
  float minRomM = 0.08f;           // min. zakres ruchu powtorzenia [m]
  float minPeakVel = 0.10f;        // min. predkosc szczytowa [m/s]
  float minDuration = 0.15f;       // min. czas fazy w gore [s]
  float bigDriftMs = 0.30f;        // korekta wieksza niz to -> flaga [m/s]
  // Ochrona przed wolnym, rownym ruchem (ciezkie powtorzenie przy stalej
  // predkosci tez "nie drga"): cisza konczy odcinek tylko, gdy biezaca
  // predkosc jest bliska zera ALBO cisza trwa dlugo.
  float vQuietMax = 0.10f;         // [m/s]
  float quietLongS = 1.5f;         // [s] tyle ciszy konczy odcinek zawsze
  float maxBiasG = 0.03f;          // wiekszego bledu nie douczamy [g]

  // --- Start serii ---
  bool startFromTop = true;        // true: przysiad/wyciskanie (ze stojaka)
  float holdS = 4.0f;              // tyle spokoju w pozycji startowej = GOTOWE [s]
  float calmAccG = 0.06f;          // "spokoj" (luzniej niz cisza): |a| - g [g]
  float calmGyroDps = 30.0f;       // "spokoj": obrot [st/s]
  float maxPauseS = 5.0f;          // dluzsza przerwa = to nie jest pauza w powtorzeniu

  static const int MAX_SEG = 4400;      // ok. 20 s ruchu bez pauzy
  static const int PREROLL = 12;        // probki sprzed startu odcinka
  static const int MAX_WIN = 64;
  static const int MAX_REPS = 16;       // max powtorzen z jednego odcinka

  // Wyniki ostatniego zakonczonego odcinka.
  Rep reps[MAX_REPS];
  int newReps = 0;
  uint16_t repTotal = 0;

  // Stan (do podgladu)
  bool quiet = false;
  bool inSegment = false;
  float lastDrift = 0;  // korekta dryfu z ostatniego odcinka [m/s]
  float aBias = 0;      // blad pionowego przyspieszenia zmierzony w ciszy [g]
  float liveV = 0;      // biezaca predkosc w odcinku (bez korekty) [m/s]
  uint16_t segEnded = 0;    // licznik zakonczonych odcinkow (do diagnostyki)
  uint16_t segDropped = 0;  // licznik odrzuconych odcinkow
  uint16_t noEccRejects = 0;// fazy w gore bez fazy w dol (np. zdjecie ze stojaka)

  // Stan serii
  enum SetState { WAIT_MOVE = 0, WAIT_CALM = 1, ARMED = 2 };
  SetState setState = WAIT_CALM;
  float calmTime = 0;       // ile trwa spokoj [s] (do paska postepu na ekranie)
  bool justArmed = false;   // true przez jedna probke po osiagnieciu GOTOWE
  bool downSeen = false;    // byla faza w dol, ktora jeszcze nie ma pary

  // Nowa seria: licznik od zera i czekanie na pozycje startowa.
  void resetSet() {
    repTotal = 0;
    newReps = 0;
    setState = startFromTop ? WAIT_MOVE : WAIT_CALM;
    calmTime = 0;
    downSeen = false;
    hasDown_ = false;
  }

  // Od razu gotowe (bez czekania) - np. do testow.
  void armNow() { arm(); }

  // Utrata probek (np. przepelnienie bufora czujnika): biezacego ruchu nie da
  // sie juz policzyc. Czekamy na nastepna cisze.
  void abortSegment() {
    inSegment = false;
    waitQuiet_ = true;
    liveV = 0;
  }

  // Jedna probka. aVertG = pionowe przyspieszenie liniowe [g] (z fuzji),
  // accNormG = |a| surowe [g], gyroDps = |zyroskop| po odjeciu biasu [st/s],
  // dt = czas od poprzedniej probki [s] (moze sie zmieniac).
  // Zwraca liczbe nowych powtorzen (sa w reps[0..n-1]).
  int update(float aVertG, float accNormG, float gyroDps, float dt) {
    newReps = 0;
    justArmed = false;
    t_ += dt;
    updateArming(accNormG, gyroDps, dt);
    quiet = updateQuiet(aVertG, accNormG, gyroDps);
    quietTime_ = quiet ? quietTime_ + dt : 0;

    // W ciszy ciezar stoi, wiec srednie pionowe przyspieszenie to blad
    // czujnika. Douczamy go i odejmujemy w kolejnym ruchu.
    // Tylko male wartosci: duzy "blad" w ciszy oznacza, ze to pion jest
    // chwilowo zle wyznaczony, a nie czujnik - tego nie wolno sie nauczyc.
    if (quiet && !inSegment && fabsf(aWinMean_) < maxBiasG)
      aBias += 0.05f * (aWinMean_ - aBias);
    aVertG -= aBias;

    // historia do "rozbiegu" odcinka
    pre_[preHead_] = aVertG;
    preDt_[preHead_] = dt;
    preHead_ = (preHead_ + 1) % PREROLL;
    if (preCount_ < PREROLL) preCount_++;

    if (!inSegment) {
      if (quiet) waitQuiet_ = false;
      if (!quiet && !waitQuiet_) startSegment();
      return 0;
    }

    if (segLen_ < MAX_SEG) {
      seg_[segLen_] = aVertG;
      segDt_[segLen_++] = dt;
      segEndT_ = t_;
      liveV += aVertG * 9.81f * dt;
      // Predkosc niemozliwa dla ciezaru = cos poszlo zle (np. upadek plytki).
      if (fabsf(liveV) > 5.0f) { abortSegment(); segDropped++; return 0; }
    } else {
      // Za dlugo bez pauzy - nie da sie skorygowac dryfu. Odrzucamy.
      inSegment = false;
      waitQuiet_ = true;
      segDropped++;
      return 0;
    }

    if (quiet && (fabsf(liveV) < vQuietMax || quietTime_ >= quietLongS)) {
      inSegment = false;
      analyzeSegment();
      segEnded++;
      liveV = 0;
    }
    return newReps;
  }

 private:
  float seg_[MAX_SEG];
  float segDt_[MAX_SEG];
  int segLen_ = 0;
  double t_ = 0;            // czas od wlaczenia [s]
  double segEndT_ = 0;      // czas konca ostatniej probki odcinka [s]
  double armT_ = 0;         // kiedy seria stala sie GOTOWA [s]
  // ostatnia faza w dol (moze byc w poprzednim odcinku - pauza na dole)
  bool hasDown_ = false;
  float downDur_ = 0;
  double downEndT_ = 0;
  float calmRun_ = 0;       // nieprzerwany spokoj [s]

  void arm() {
    setState = ARMED;
    armT_ = t_;
    justArmed = true;
    downSeen = false;
    hasDown_ = false;
  }

  // Spokoj = brak wyraznych przyspieszen i obrotow (oddech, drobne drgania
  // sa dozwolone). Gotowe po holdS sekundach nieprzerwanego spokoju.
  void updateArming(float accNormG, float gyroDps, float dt) {
    bool calm = fabsf(accNormG - gRef) < calmAccG && gyroDps < calmGyroDps;
    calmRun_ = calm ? calmRun_ + dt : 0;
    if (setState == WAIT_MOVE) {
      calmTime = 0;
      // pierwszy wyrazny ruch = zdejmowanie sztangi ze stojaka
      if (!calm) setState = WAIT_CALM;
    } else if (setState == WAIT_CALM) {
      calmTime = calmRun_;
      if (calmRun_ >= holdS) arm();
    }
  }
  float pre_[PREROLL];
  float preDt_[PREROLL];
  int preHead_ = 0, preCount_ = 0;
  float win_[MAX_WIN];
  float aWin_[MAX_WIN];
  float aWinMean_ = 0;
  float quietTime_ = 0;
  int winHead_ = 0, winCount_ = 0;
  int gyroCalm_ = 0;
  bool waitQuiet_ = true;

  bool updateQuiet(float aVertG, float accNormG, float gyroDps) {
    int w = quietWindow > MAX_WIN ? MAX_WIN : quietWindow;
    win_[winHead_] = accNormG;
    aWin_[winHead_] = aVertG;
    winHead_ = (winHead_ + 1) % w;
    if (winCount_ < w) winCount_++;
    gyroCalm_ = (gyroDps < quietGyroDps) ? gyroCalm_ + 1 : 0;
    if (winCount_ < w || gyroCalm_ < w) return false;
    float mean = 0, am = 0;
    for (int i = 0; i < w; i++) { mean += win_[i]; am += aWin_[i]; }
    mean /= w;
    aWinMean_ = am / w;
    float var = 0;
    for (int i = 0; i < w; i++) var += (win_[i] - mean) * (win_[i] - mean);
    float sd = sqrtf(var / w);
    return sd < quietAccelStdG && fabsf(mean - gRef) < quietMeanTolG;
  }

  void startSegment() {
    inSegment = true;
    segLen_ = 0;
    liveV = 0;
    segEndT_ = t_;
    // dokladamy ostatnie probki sprzed wykrycia ruchu (najstarsze najpierw)
    for (int k = 0; k < preCount_; k++) {
      int idx = (preHead_ - preCount_ + k + PREROLL) % PREROLL;
      seg_[segLen_] = pre_[idx];
      segDt_[segLen_++] = preDt_[idx];
      liveV += pre_[idx] * 9.81f * preDt_[idx];
    }
  }

  void analyzeSegment() {
    int n = segLen_;
    if (n < 10) return;

    // 1) przyspieszenie -> predkosc (w miejscu, tablica seg_ staje sie v)
    float v = 0, total = 0;
    for (int i = 0; i < n; i++) {
      v += seg_[i] * 9.81f * segDt_[i];
      seg_[i] = v;
      total += segDt_[i];
    }
    // 2) korekta dryfu: na koncu ma byc 0, odejmujemy liniowo w czasie
    float drift = seg_[n - 1];
    lastDrift = drift;
    float t = 0;
    for (int i = 0; i < n; i++) {
      t += segDt_[i];
      seg_[i] -= drift * t / total;
    }
    uint8_t flags = fabsf(drift) > bigDriftMs ? REP_FLAG_BIG_DRIFT : 0;

    // czas poczatku odcinka (probka 0 zaczyna sie w segStartT)
    double segStartT = segEndT_ - total;

    // 3) fazy w dol i w gore, po kolei w czasie
    int i = 0;
    double tAcc = segStartT;   // czas poczatku probki i
    while (i < n && newReps < MAX_REPS) {
      int dir = seg_[i] > vStart ? 1 : (seg_[i] < -vStart ? -1 : 0);
      if (dir == 0) { tAcc += segDt_[i]; i++; continue; }
      int s = i;
      double ts = tAcc;
      while (s > 0 && seg_[s - 1] * dir > vEdge) { s--; ts -= segDt_[s]; }
      int e = i;
      while (e < n - 1 && seg_[e + 1] * dir > vEdge) e++;
      float disp = 0, peak = 0, dur = 0;
      for (int k = s; k <= e; k++) {
        disp += seg_[k] * dir * segDt_[k];
        dur += segDt_[k];
        if (seg_[k] * dir > peak) peak = seg_[k] * dir;
      }
      double te = ts + dur;
      // nastepna probka po fazie
      for (int k = i; k <= e; k++) tAcc += segDt_[k];
      i = e + 1;

      if (setState != ARMED || ts < armT_) continue;   // przed GOTOWE - pomijamy
      if (disp < minRomM) continue;                     // za maly ruch

      if (dir < 0) {
        hasDown_ = true;
        downSeen = true;
        downDur_ = dur;
        downEndT_ = te;
        continue;
      }
      if (peak < minPeakVel || dur < minDuration) continue;
      float pause = hasDown_ ? (float)(ts - downEndT_) : 0;
      if (pause < 0) pause = 0;
      if (startFromTop && !hasDown_) { noEccRejects++; continue; }
      bool withEcc = hasDown_ && (startFromTop || pause <= maxPauseS);
      Rep &r = reps[newReps++];
      r.number = ++repTotal;
      r.meanVel = disp / dur;
      r.peakVel = peak;
      r.rom = disp;
      r.duration = dur;
      r.eccS = withEcc ? downDur_ : 0;
      r.pauseS = withEcc ? pause : 0;
      r.flags = flags;
      hasDown_ = false;
      downSeen = false;
    }
  }
};

}  // namespace liftup
