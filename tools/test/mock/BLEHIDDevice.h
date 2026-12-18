#pragma once
#include "BLEDevice.h"
struct BLEHIDDevice {
  explicit BLEHIDDevice(BLEServer *) {}
  BLECharacteristic *inputReport(uint8_t) { return new BLECharacteristic(); }
  BLECharacteristic *manufacturer() { return new BLECharacteristic(); } void pnp(uint8_t, uint16_t, uint16_t, uint16_t) {}
  void hidInfo(uint8_t, uint8_t) {} void reportMap(uint8_t *, uint16_t) {} void startServices() {}
  void setBatteryLevel(uint8_t) {} BLEService *hidService() { static BLEService s; return &s; }
};
