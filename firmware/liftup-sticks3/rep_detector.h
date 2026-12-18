// rep_detector.h - wykrywanie powtorzen i pomiar fazy w gore (krok 2).
//
// Czysty C++ bez Arduino: ten sam kod dziala na plytce i na komputerze
// (testy w tools/test/, odtwarzanie nagran CSV).
//
// Idea:
//  1. "Postoj" = przez ok. 150 ms pionowe przyspieszenie jest bliskie zera
//     (srednio ponizej 0,015 g, bez wyraznych drgan), urzadzenie sie nie
//     obraca I policzona predkosc jest bliska zera. Ostatni warunek jest
//     wazny: wolny, rowny ruch (np. powolne schodzenie w przysiadzie) tez
//     ma przyspieszenie ok. 0, ale predkosc nie jest zerowa - to NIE postoj.
//     (Do wersji 3.3 wolny ruch bywal brany za bezruch, czesc ruchu
//     ginela i predkosci wychodzily bledne - poprawione w wersji 4.)
//  2. Odcinek ruchu = wszystko miedzy dwoma postojami, probka po probce,
//     bez przerw. Konczy sie tez w gornym punkcie powtorzenia (predkosc
//     przechodzi z dodatniej na zero po fazie w gore), wiec wynik jest
//     zaraz po kazdym powtorzeniu, nawet bez zatrzymania u gory.
//  3. Na koncu odcinka calkujemy przyspieszenie do predkosci. Predkosc na
//     koncu MUSI wynosic 0 (ciezar stoi), wiec to, co zostalo, jest dryfem.
//     Odejmujemy go liniowo w czasie (korekta dryfu).
//  4. Faza robocza = kazdy fragment, w ktorym ciezar jedzie w gore
//     (predkosc > 0) o co najmniej minRomM. Dla kazdego liczymy srednia
//     predkosc (droga / czas), szczytowa predkosc, zakres ruchu i czas.
//
// Wynik powtorzenia pojawia sie zaraz po dojsciu do gory (na zywo).
// Krotki postoj u gory (oddech, ok. 0,2 s) daje dokladniejsza korekte
// dryfu niz ruch bez zatrzymania.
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
  float vQuietMax = 0.06f;         // [m/s]
  float quietLongS = 2.0f;         // [s] tyle ciszy (i ~0 przysp.) konczy odcinek zawsze
  // Postoj (koniec odcinka) - luzniej niz cisza, bo sztanga na plecach
  // albo w rekach nigdy nie stoi idealnie (oddech, kolysanie).
  float stopStdG = 0.03f;          // max drgania pionowego przysp. [g]
  float stopMeanG = 0.015f;        // max srednie pionowe przysp. [g]
  float stopGyroDps = 40.0f;       // max obrot [st/s]
  bool topAnchor = true;           // koniec odcinka w gornym punkcie powtorzenia
  float vTopTurn = 0.20f;          // zejscie szybsze niz to = koniec gory [m/s]
  float vStopAfterPhase = 0.40f;   // max dryf przy postoju po skonczonej fazie [m/s]
  float vShadowStart = 0.08f;      // wolny ruch w "postoju" - start odcinka [m/s]
  float maxBiasG = 0.03f;          // wiekszego bledu nie douczamy [g]

  // --- Start serii ---
  bool startFromTop = true;        // true: przysiad/wyciskanie (ze stojaka)
  float holdS = 4.0f;              // tyle spokoju w pozycji startowej = GOTOWE [s]
  float calmAccG = 0.06f;          // "spokoj" (luzniej niz cisza): |a| - g [g]
  float calmGyroDps = 30.0f;       // "spokoj": obrot [st/s]
  float maxPauseS = 5.0f;          // dluzsza przerwa = to nie jest pauza w powtorzeniu

  static const int MAX_SEG = 4400;      // ok. 20 s ruchu bez pauzy
  static const int PREROLL = 400;       // probki sprzed startu odcinka (ok. 2 s)
  static const int MAX_WIN = 64;
  static const int MAX_REPS = 16;       // max powtorzen z jednego odcinka
  static const int MAX_TAIL = 256;      // koncowka przenoszona do nowego odcinka

  // Wyniki ostatniego zakonczonego odcinka.
  Rep reps[MAX_REPS];
  int newReps = 0;
  uint16_t repTotal = 0;

  // Stan (do podgladu)
  bool quiet = false;
  bool stop = false;        // postoj (patrz wyzej)
  bool inSegment = false;
  float lastDrift = 0;  // korekta dryfu z ostatniego odcinka [m/s]
  float aBias = 0;      // blad pionowego przyspieszenia zmierzony w ciszy [g]
  float liveV = 0;      // biezaca predkosc w odcinku (bez korekty) [m/s]
  uint16_t segEnded = 0;    // licznik zakonczonych odcinkow (do diagnostyki)
  uint16_t segDropped = 0;  // licznik odrzuconych odcinkow
  uint16_t noEccRejects = 0;// fazy w gore bez fazy w dol (np. zdjecie ze stojaka)
  uint16_t topEnds = 0;     // odcinki zakonczone w gornym punkcie (bez postoju)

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
    outCount_ = 0;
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
    quietTime_ = (quiet && fabsf(aWinMean_ - aBias) < stopMeanG) ? quietTime_ + dt : 0;

    // W ciszy ciezar stoi, wiec srednie pionowe przyspieszenie to blad
    // czujnika. Douczamy go i odejmujemy w kolejnym ruchu.
    // Tylko male wartosci: duzy "blad" w ciszy oznacza, ze to pion jest
    // chwilowo zle wyznaczony, a nie czujnik - tego nie wolno sie nauczyc.
    // Uczymy sie dopiero po 0,5 s ciszy, zeby nie wziac za blad poczatku
    // bardzo wolnego ruchu.
    if (quiet && quietTime_ >= 0.5f && !inSegment && fabsf(aWinMean_) < maxBiasG)
      aBias += 0.01f * (aWinMean_ - aBias);
    aVertG -= aBias;
    stop = updateStop(aVertG, gyroDps);

    // historia do "rozbiegu" odcinka
    if (!inSegment && shadowCount_ >= PREROLL)
      shadowV_ -= pre_[preHead_] * 9.81f * preDt_[preHead_];   // wypada najstarsza
    pre_[preHead_] = aVertG;
    preDt_[preHead_] = dt;
    preHead_ = (preHead_ + 1) % PREROLL;
    if (preCount_ < PREROLL) preCount_++;

    if (!inSegment) {
      if (outCount_ < PREROLL) outCount_++;
      // Predkosc "w tle" od konca odcinka. Bardzo wolny, rowny ruch tez
      // wyglada jak postoj - ale predkosc rosnie. Wtedy zaczynamy odcinek
      // od miejsca, gdzie ruch sie zaczal (probki sa w historii).
      shadowV_ += aVertG * 9.81f * dt;
      if (shadowCount_ < PREROLL) shadowCount_++;
      if (quietTime_ >= 0.3f) { shadowV_ = 0; shadowCount_ = 0; }   // pewny bezruch
      if (waitQuiet_) {
        // po bledzie czekamy na pewny bezruch
        if (quiet || stop) waitQuiet_ = false;
        shadowV_ = 0;
        shadowCount_ = 0;
        return 0;
      }
      if (!stop || fabsf(shadowV_) > vShadowStart) startSegment(true);
      return 0;
    }

    if (segLen_ >= MAX_SEG) {
      // Bardzo dlugo bez postoju. Liczymy, co jest (zakladajac zatrzymanie),
      // i zaczynamy nowy odcinek.
      analyzeSegment(true);
      segEnded++;
      startSegment(false);
      return newReps;
    }
    seg_[segLen_] = aVertG;
    segDt_[segLen_++] = dt;
    segEndT_ = t_;
    liveV += aVertG * 9.81f * dt;
    // Predkosc niemozliwa dla ciezaru = cos poszlo zle (np. upadek plytki).
    if (fabsf(liveV) > 5.0f) { abortSegment(); segDropped++; return 0; }

    // sledzenie biezacej fazy (kierunek, szczyt predkosci, droga)
    int dir = liveV > vStart ? 1 : (liveV < -vStart ? -1 : 0);
    if (dir != 0 && dir != phaseDir_) {
      prevPhaseBig_ = phaseDisp_ >= minRomM;
      phaseDir_ = dir;
      phasePeak_ = 0;
      phaseDisp_ = 0;
    }
    if (phaseDir_ != 0) {
      float vd = liveV * phaseDir_;
      if (vd > phasePeak_) phasePeak_ = vd;
      if (vd > 0) phaseDisp_ += vd * dt;
    }
    // gora powtorzenia: miejsce, gdzie predkosc spadla do zera po fazie w gore
    if (phaseDir_ == 1 && phaseDisp_ >= minRomM && liveV <= 0 && crossIdx_ < 0)
      crossIdx_ = segLen_;
    if (phaseDir_ == 1 && liveV > vEdge) crossIdx_ = -1;

    // Postoj konczy odcinek, gdy predkosc jest bliska zera. Po skonczonej
    // fazie (ciezar przejechal >= minRomM i wyraznie zwolnil) wystarczy
    // luzniejszy warunek - wtedy pozostala predkosc to dryf czujnika.
    // (Albo: poprzednia faza byla duza, a obecna to tylko dryf po niej.)
    bool phaseDone = fabsf(liveV) < vStopAfterPhase &&
                     ((phaseDisp_ >= minRomM && fabsf(liveV) < 0.5f * phasePeak_) ||
                      (prevPhaseBig_ && phaseDisp_ < 0.5f * minRomM));
    // Dluga cisza (np. sztanga odlozona) tez konczy odcinek - ale przy duzej
    // predkosci dopiero po 5 s (wolny, rowny ruch tez bywa "cichy").
    bool longQuiet = quietTime_ >= quietLongS && (fabsf(liveV) < vStopAfterPhase || quietTime_ >= 5.0f);
    bool stopped = (stop && (fabsf(liveV) < vQuietMax || phaseDone)) || longQuiet;
    if (stopped) {
      inSegment = false;
      analyzeSegment(true);
      segEnded++;
      liveV = 0;
    } else if (topAnchor && crossIdx_ > 0 && liveV < -vTopTurn) {
      // Ruch w dol zaraz po gorze (bez zatrzymania): dzielimy odcinek w
      // gornym punkcie. Powtorzenie liczymy od razu, reszta (poczatek
      // zejscia) przechodzi do nowego odcinka.
      int keep = segLen_ - crossIdx_;
      if (keep > MAX_TAIL) keep = MAX_TAIL;      // (w praktyce kilkadziesiat probek)
      int from = segLen_ - keep;
      float tailT = 0;
      for (int k = 0; k < keep; k++) {
        tailA_[k] = seg_[from + k];
        tailDt_[k] = segDt_[from + k];
        tailT += tailDt_[k];
      }
      double endT = segEndT_;
      segLen_ = from;
      segEndT_ = endT - tailT;
      analyzeSegment(false);
      segEnded++;
      topEnds++;
      startSegment(false);
      for (int k = 0; k < keep; k++) {
        seg_[k] = tailA_[k];
        segDt_[k] = tailDt_[k];
        liveV += tailA_[k] * 9.81f * tailDt_[k];
      }
      segLen_ = keep;
      segEndT_ = endT;
      phaseDir_ = -1;
      phasePeak_ = fabsf(liveV);
      phaseDisp_ = 0;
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
  float vWin_[MAX_WIN];
  int vHead_ = 0, vCount_ = 0, gyroStop_ = 0;
  int phaseDir_ = 0;        // biezaca faza: 1 w gore, -1 w dol, 0 brak
  bool prevPhaseBig_ = false;
  float phasePeak_ = 0, phaseDisp_ = 0;
  int crossIdx_ = -1;       // indeks gornego punktu w biezacym odcinku
  float tailA_[MAX_TAIL];
  float tailDt_[MAX_TAIL];
  int outCount_ = 0;        // probki od konca ostatniego odcinka
  float shadowV_ = 0;       // predkosc w tle poza odcinkiem [m/s]
  int shadowCount_ = 0;

  // Postoj: okno pionowego przyspieszenia (juz bez bledu) - male drgania,
  // srednia bliska zera, brak wyraznego obrotu.
  bool updateStop(float aVertG, float gyroDps) {
    int w = quietWindow > MAX_WIN ? MAX_WIN : quietWindow;
    vWin_[vHead_] = aVertG;
    vHead_ = (vHead_ + 1) % w;
    if (vCount_ < w) vCount_++;
    gyroStop_ = (gyroDps < stopGyroDps) ? gyroStop_ + 1 : 0;
    if (vCount_ < w || gyroStop_ < w) return false;
    float m = 0;
    for (int i = 0; i < w; i++) m += vWin_[i];
    m /= w;
    if (fabsf(m) >= stopMeanG) return false;
    float var = 0;
    for (int i = 0; i < w; i++) var += (vWin_[i] - m) * (vWin_[i] - m);
    return sqrtf(var / w) < stopStdG;
  }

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

  // withPreroll = true: ruch zaczyna sie po postoju, dokladamy probki
  // sprzed wykrycia ruchu. false: odcinek zaczyna sie od razu po
  // poprzednim (gorny punkt powtorzenia), bez dziury w danych.
  void startSegment(bool withPreroll) {
    inSegment = true;
    segLen_ = 0;
    liveV = 0;
    phaseDir_ = 0;
    prevPhaseBig_ = false;
    phasePeak_ = 0;
    phaseDisp_ = 0;
    crossIdx_ = -1;
    segEndT_ = t_;
    int pc = preCount_ < outCount_ ? preCount_ : outCount_;
    outCount_ = 0;
    shadowV_ = 0;
    shadowCount_ = 0;
    if (!withPreroll) return;
    // dokladamy ostatnie probki sprzed wykrycia ruchu (najstarsze najpierw),
    // ale nie te, ktore juz byly w poprzednim odcinku
    for (int k = 0; k < pc; k++) {
      int idx = (preHead_ - pc + k + PREROLL) % PREROLL;
      seg_[segLen_] = pre_[idx];
      segDt_[segLen_++] = preDt_[idx];
      liveV += pre_[idx] * 9.81f * preDt_[idx];
    }
  }

  // endStopped = true: na koncu odcinka ciezar stoi, wiec predkosc na
  // koncu MUSI wynosic 0 - reszte odejmujemy jako dryf. false (gorny punkt
  // powtorzenia): predkosc na koncu z definicji jest ok. 0, korekty nie ma.
  void analyzeSegment(bool endStopped) {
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
    float drift = endStopped ? seg_[n - 1] : 0.0f;
    lastDrift = drift;
    // Dryf po dluzszym odcinku mowi, o ile mylimy sie w pionowym
    // przyspieszeniu - douczamy (pomaga, gdy u gory nie ma pelnego bezruchu).
    if (endStopped && total > 0.8f) {
      aBias += 0.5f * drift / (9.81f * total);
      if (aBias > maxBiasG) aBias = maxBiasG;
      if (aBias < -maxBiasG) aBias = -maxBiasG;
    }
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
