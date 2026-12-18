// raw_recorder.h - nagrywanie surowych danych z czujnika w pamieci
// urzadzenia (bez komputera, np. na silowni).
//
// Urzadzenie caly czas (w trybie LIFT i JUMP) zapisuje ostatnie minuty
// odczytow w pamieci RAM, w kolko (najstarsze sa nadpisywane). Po
// treningu: podlacz USB (NIE wylaczaj urzadzenia - po wylaczeniu nagranie
// znika) i wyslij komende DUMP, albo uruchom
//   python3 tools/record_raw.py <port> nagranie.csv --dump
// Nagranie mozna potem "odtworzyc" na komputerze (tools/test/replay.cpp)
// tym samym kodem, ktory liczy na urzadzeniu, i stroic progi.
//
// Czysty C++ (na komputerze uzywa malloc).

#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#ifdef ARDUINO
#include <esp_heap_caps.h>
#endif

namespace liftup {

// Zdarzenia zapisywane razem z probka (bity w polu flags)
const uint16_t REC_EV_CAL = 0x01;      // kalibracja
const uint16_t REC_EV_ARMED = 0x02;    // seria GOTOWA
const uint16_t REC_EV_NEWSET = 0x04;   // nowa seria (przycisk A / aplikacja)
const uint16_t REC_EV_GAP = 0x08;      // przerwa w odczycie > 50 ms
const uint16_t REC_EV_REP = 0x10;      // urzadzenie policzylo powtorzenie
const uint16_t REC_EV_JUMP = 0x20;     // urzadzenie policzylo skok
const uint16_t REC_MODE_LIFT = 0x100;  // probka z trybu LIFT
const uint16_t REC_MODE_JUMP = 0x200;  // probka z trybu JUMP

struct RecSample {
  uint16_t dt10us;          // czas od poprzedniej probki [10 us]
  int16_t a[3];             // przyspieszenie [g * 4096]
  int16_t g[3];             // zyroskop [st/s * 16]
  uint16_t flags;
};

class RecorderRing {
 public:
  RecSample *buf = nullptr;
  uint32_t capacity = 0;    // ile probek miesci sie w pamieci
  uint32_t count = 0;       // ile jest zapisanych (<= capacity)
  uint32_t head = 0;        // gdzie zapisac nastepna
  uint16_t mode = REC_MODE_LIFT;
  bool enabled = true;
  bool inPsram = false;

  // Rezerwuje pamiec. Najpierw probuje zewnetrznej pamieci PSRAM (minuty
  // nagrania), jesli jej nie ma - mniejszy bufor w zwyklej pamieci.
  void begin(uint32_t psramSamples = 131072, uint32_t ramSamples = 3000) {
#ifdef ARDUINO
    buf = (RecSample *)heap_caps_malloc(psramSamples * sizeof(RecSample), MALLOC_CAP_SPIRAM);
    if (buf) { capacity = psramSamples; inPsram = true; return; }
    buf = (RecSample *)heap_caps_malloc(ramSamples * sizeof(RecSample), MALLOC_CAP_8BIT);
    if (buf) capacity = ramSamples;
#else
    (void)ramSamples;
    buf = (RecSample *)malloc(psramSamples * sizeof(RecSample));
    if (buf) capacity = psramSamples;
#endif
  }

  void clear() { count = 0; head = 0; pending_ = 0; }
  void event(uint16_t ev) { pending_ |= ev; }

  void add(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
    if (!buf || !enabled) return;
    RecSample &s = buf[head];
    float d = dt * 100000.0f;
    s.dt10us = d > 65535 ? 65535 : (uint16_t)(d + 0.5f);
    s.a[0] = q(ax * 4096.0f); s.a[1] = q(ay * 4096.0f); s.a[2] = q(az * 4096.0f);
    s.g[0] = q(gx * 16.0f); s.g[1] = q(gy * 16.0f); s.g[2] = q(gz * 16.0f);
    s.flags = pending_ | mode;
    pending_ = 0;
    head = (head + 1) % capacity;
    if (count < capacity) count++;
  }

  // Wynik kalibracji jako specjalna probka (dt = 0, flaga REC_EV_CAL):
  // srednie przyspieszenie i zyroskop z bezruchu. Odtwarzanie na komputerze
  // robi z nich te sama kalibracje.
  void addCal(float ax, float ay, float az, float gx, float gy, float gz) {
    if (!buf || !enabled) return;
    uint16_t keep = pending_;
    pending_ = REC_EV_CAL;
    add(ax, ay, az, gx, gy, gz, 0);
    pending_ = keep & ~REC_EV_CAL;
  }

  // i-ta probka od najstarszej (0 .. count-1)
  const RecSample &at(uint32_t i) const {
    uint32_t start = (head + capacity - count) % capacity;
    return buf[(start + i) % capacity];
  }

  float seconds() const { return count * 0.005f; }

 private:
  uint16_t pending_ = 0;
  static int16_t q(float x) {
    if (x > 32767) return 32767;
    if (x < -32768) return -32768;
    return (int16_t)lroundf(x);
  }
};

}  // namespace liftup
