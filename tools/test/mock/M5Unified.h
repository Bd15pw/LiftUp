// Atrapa (mock) biblioteki M5Unified - tylko do sprawdzenia na komputerze,
// czy firmware sie kompiluje (bez Arduino). Nie dziala naprawde.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <string>
inline unsigned long millis() { return 0; }
inline unsigned long micros() { return 0; }
inline void delay(unsigned long) {}
inline long random(long a, long b) { return a; }
inline long random(long b) { return 0; }
inline void randomSeed(unsigned long) {}
inline uint32_t esp_random() { return 4; }
inline void esp_restart() {}
struct SerialMock {
  explicit operator bool() const { return true; }
  int available() { return 0; }
  int read() { return -1; }
  template <class T> void print(T) {}
  template <class T> void print(T, int) {}
  template <class T> void println(T) {}
  template <class T> void println(T, int) {}
  void println() {}
  template <class... A> void printf(const char *, A...) {}
  void flush() {}
};
extern SerialMock Serial;
namespace fonts { struct F {}; extern F Font2, Font4, Font7; }
enum textdatum_t { top_left, top_right, middle_center, bottom_center };
struct GfxBase {
  int width() { return 240; } int height() { return 135; }
  void setTextDatum(textdatum_t) {} void setTextColor(uint16_t) {} void setTextColor(uint16_t, uint16_t) {}
  void drawString(const char *, int, int, fonts::F *) {}
  void fillScreen(uint16_t) {} void fillRect(int, int, int, int, uint16_t) {}
  void drawFastHLine(int, int, int, uint16_t) {}
  void drawRoundRect(int, int, int, int, int, uint16_t) {} void fillRoundRect(int, int, int, int, int, uint16_t) {}
  void fillCircle(int, int, int, uint16_t) {} void fillEllipse(int, int, int, int, uint16_t) {}
  void fillTriangle(int, int, int, int, int, int, uint16_t) {} void drawLine(int, int, int, int, uint16_t) {}
  void drawWideLine(int, int, int, int, int, uint16_t) {} void fillArc(int, int, int, int, int, int, uint16_t) {}
};
struct DisplayMock : GfxBase {
  void setRotation(int) {} void setBrightness(int) {}
  void setClipRect(int, int, int, int) {} void clearClipRect() {}
  void sleep() {}
};
struct M5Canvas : GfxBase {
  explicit M5Canvas(DisplayMock *) {}
  void setColorDepth(int) {} void createSprite(int, int) {} void pushSprite(int, int) {}
};
struct Btn { void setHoldThresh(int) {} bool wasClicked() { return false; } bool wasHold() { return false; } };
namespace m5 {
struct IMU_Class {
  enum sensor_mask_t { sensor_mask_none = 0, sensor_mask_accel = 1, sensor_mask_gyro = 2 };
  struct v3 { float x, y, z; };
  struct imu_data_t { uint32_t usec; v3 accel, gyro; };
  bool isEnabled() { return true; }
  int update() { return 0; }
  imu_data_t getImuData() { return {}; }
};
}
struct I2CMock { bool writeRegister8(uint8_t, uint8_t, uint8_t, uint32_t) { return true; } };
struct SpeakerMock { void setVolume(int) {} void tone(int, int) {} };
struct PowerMock { int getBatteryLevel() { return 50; } void powerOff() {} };
struct CfgMock { int serial_baudrate; };
struct M5Mock {
  DisplayMock Display; m5::IMU_Class Imu; Btn BtnA, BtnB; SpeakerMock Speaker; PowerMock Power; I2CMock In_I2C;
  CfgMock config() { return {}; } void begin(CfgMock) {} void update() {}
};
extern M5Mock M5;
