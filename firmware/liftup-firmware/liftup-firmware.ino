#include "LSM6DS3.h"
#include "Wire.h"
#include <ArduinoBLE.h>

LSM6DS3 myIMU(I2C_MODE, 0x6A);

// --- BLE ---
BLEService vbtService("19B10000-E8F2-537E-4F6C-D104768A1214");
BLECharacteristic dataCharacteristic("19B10001-E8F2-537E-4F6C-D104768A1214",
                                      BLERead | BLENotify, 40);
BLECharacteristic controlCharacteristic("19B10002-E8F2-537E-4F6C-D104768A1214",
                                          BLEWrite, 20);

// --- Kalibracja ---
float gravX = 0, gravY = 0, gravZ = 0;
int mainAxis = 2;
float mainAxisGravity = 0;

// --- Predkosc ---
float velocity = 0;
unsigned long lastTime = 0;

const float STILL_THRESHOLD = 0.04;
const float MOVE_THRESHOLD = 0.05;
const unsigned long MIN_REP_DURATION = 400;
const float MIN_PEAK_VELOCITY = 0.15;

// --- Maszyna stanow ---
enum RepState { SPOCZYNEK, RUCH_A, RUCH_B };
RepState state = SPOCZYNEK;

int repCount = 0;
float peakVelocity = 0;
unsigned long repStartTime = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial); // UWAGA: na baterii (bez komputera) to zawiesi program - do usuniecia przed praca bez USB

  if (myIMU.begin() != 0) {
    Serial.println("Blad: nie widze czujnika IMU!");
    while (1);
  }

  if (!BLE.begin()) {
    Serial.println("Blad: nie udalo sie uruchomic BLE!");
    while (1);
  }

  BLE.setLocalName("Bartek-LiftUp");
  BLE.setAdvertisedService(vbtService);
  vbtService.addCharacteristic(dataCharacteristic);
  vbtService.addCharacteristic(controlCharacteristic);
  BLE.addService(vbtService);
  dataCharacteristic.writeValue("READY");
  BLE.advertise();

  Serial.println("BLE uruchomione. Urzadzenie widoczne jako 'Bartek-LiftUp'.");

  Serial.println("Poloz plytke nieruchomo w docelowej orientacji. Kalibracja za 3 sekundy...");
  delay(3000);
  calibrate();

  Serial.println("Kalibracja OK. Mozesz zaczac ruszac plytka.");
  lastTime = millis();
}

void calibrate() {
  const int samples = 200;
  float sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < samples; i++) {
    sx += myIMU.readFloatAccelX();
    sy += myIMU.readFloatAccelY();
    sz += myIMU.readFloatAccelZ();
    delay(5);
  }
  gravX = sx / samples;
  gravY = sy / samples;
  gravZ = sz / samples;

  float absX = abs(gravX), absY = abs(gravY), absZ = abs(gravZ);
  if (absX >= absY && absX >= absZ) {
    mainAxis = 0; mainAxisGravity = gravX;
  } else if (absY >= absX && absY >= absZ) {
    mainAxis = 1; mainAxisGravity = gravY;
  } else {
    mainAxis = 2; mainAxisGravity = gravZ;
  }
}

void loop() {
  BLE.poll();

  if (controlCharacteristic.written()) {
    handleCommand();
  }

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  float ax = myIMU.readFloatAccelX() - gravX;
  float ay = myIMU.readFloatAccelY() - gravY;
  float az = myIMU.readFloatAccelZ() - gravZ;

  float accelMag = sqrt(ax*ax + ay*ay + az*az);

  float signedAccel;
  if (mainAxis == 0) signedAccel = ax;
  else if (mainAxis == 1) signedAccel = ay;
  else signedAccel = az;

  if (mainAxisGravity < 0) signedAccel = -signedAccel;

  float accelMS2 = signedAccel * 9.81;

  if (accelMag > STILL_THRESHOLD) {
    velocity += accelMS2 * dt;
  } else {
    velocity = 0;
  }

  updateRepCounter(now, accelMag);

  delay(20);
}

void handleCommand() {
  int len = controlCharacteristic.valueLength();
  char buffer[21] = {0};
  controlCharacteristic.readValue(buffer, len);

  Serial.print("Otrzymano komende: ");
  Serial.println(buffer);

  if (strcmp(buffer, "RESET") == 0) {
    repCount = 0;
    velocity = 0;
    state = SPOCZYNEK;

    Serial.println(">>> RESET: zerowanie licznika + nowa kalibracja");
    dataCharacteristic.writeValue("CALIBRATING");

    // Plytka musi lezec nieruchomo przez ok. 1 sekunde
    calibrate();

    lastTime = millis(); // zeby dt po kalibracji nie bylo skokowe

    Serial.println(">>> Kalibracja zakonczona. Gotowe do nowej serii.");
    dataCharacteristic.writeValue("READY");
  }
}

void updateRepCounter(unsigned long now, float accelMag) {
  switch (state) {

    case SPOCZYNEK:
      if (velocity > MOVE_THRESHOLD) {
        state = RUCH_A; repStartTime = now; peakVelocity = velocity;
      } else if (velocity < -MOVE_THRESHOLD) {
        state = RUCH_B; repStartTime = now; peakVelocity = velocity;
      }
      break;

    case RUCH_A:
      if (velocity > peakVelocity) peakVelocity = velocity;
      if (velocity < -MOVE_THRESHOLD) state = RUCH_B;
      break;

    case RUCH_B:
      if (velocity < peakVelocity) peakVelocity = velocity;

      if (abs(velocity) < STILL_THRESHOLD * 2 && accelMag < STILL_THRESHOLD) {
        unsigned long duration = now - repStartTime;

        if (duration >= MIN_REP_DURATION && abs(peakVelocity) >= MIN_PEAK_VELOCITY) {
          repCount++;

          Serial.print(">>> POWTORZENIE #");
          Serial.print(repCount);
          Serial.print("  Czas: ");
          Serial.print(duration);
          Serial.print(" ms   Szczytowa predkosc: ");
          Serial.print(peakVelocity, 3);
          Serial.println(" m/s");

          char message[40];
          snprintf(message, sizeof(message), "REP:%d,V:%.2f,T:%lu",
                    repCount, peakVelocity, duration);
          dataCharacteristic.writeValue(message);

        } else {
          Serial.println("(zignorowano zbyt krotki/slaby ruch)");
        }

        state = SPOCZYNEK;
      }
      break;
  }
}
