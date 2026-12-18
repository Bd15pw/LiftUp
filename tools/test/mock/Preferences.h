#pragma once
struct Preferences {
  bool begin(const char *, bool) { return true; }
  bool getBool(const char *, bool d) { return d; } float getFloat(const char *, float d) { return d; }
  void putBool(const char *, bool) {} void putFloat(const char *, float) {}
  void end() {}
  uint8_t getUChar(const char *, uint8_t d) { return d; } void putUChar(const char *, uint8_t) {}
};
