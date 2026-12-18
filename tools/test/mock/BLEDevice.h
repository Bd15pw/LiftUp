#pragma once
#include <string>
#include <cstdint>
#include <cstddef>
struct BLECharacteristic;
struct BLECharacteristicCallbacks { virtual void onWrite(BLECharacteristic *) {} virtual ~BLECharacteristicCallbacks() {} };
struct BLEDescriptor {};
struct BLECharacteristic {
  enum { PROPERTY_READ = 1, PROPERTY_WRITE = 2, PROPERTY_NOTIFY = 4, PROPERTY_WRITE_NR = 8 };
  void addDescriptor(BLEDescriptor *) {} void setCallbacks(BLECharacteristicCallbacks *) {}
  void setValue(uint8_t *, size_t) {} void setValue(const char *) {} void notify() {} std::string getValue() { return ""; }
};
struct BLEUUID {};
struct BLEService { BLEUUID getUUID() { return {}; } BLECharacteristic *createCharacteristic(const char *, uint32_t) { return new BLECharacteristic(); } void start() {} };
struct BLEServer;
struct BLEServerCallbacks { virtual void onConnect(BLEServer *) {} virtual void onDisconnect(BLEServer *) {} virtual ~BLEServerCallbacks() {} };
struct BLEServer { void setCallbacks(BLEServerCallbacks *) {} BLEService *createService(const char *) { return new BLEService(); } };
struct BLEAdvertising { void addServiceUUID(BLEUUID) {} void setAppearance(uint16_t) {} void addServiceUUID(const char *) {} void setScanResponse(bool) {} };
struct BLEDevice {
  static void init(const char *) {} static BLEServer *createServer() { return new BLEServer(); }
  static BLEAdvertising *getAdvertising() { static BLEAdvertising a; return &a; } static void startAdvertising() {}
};
