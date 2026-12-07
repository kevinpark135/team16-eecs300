#pragma once

#include <Wire.h>
#include "directionSettings.hpp"
#include "sparkfun/SparkFun_VL53L5CX_Library.h"

namespace lidar {
const int GRID_SIZE = 8;
const int ZONE_COUNT = GRID_SIZE * GRID_SIZE;
// Share the I2C bus, but use separate LPn pins to assign unique sensor addresses.
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int LPN_PIN_1 = 26;  // Left LiDAR LPn pin.
const int LPN_PIN_2 = 19;
const uint8_t DEFAULT_SENSOR_ADDRESS = 0x29;
const uint8_t SENSOR_1_ADDRESS = 0x30;
const uint8_t SENSOR_2_ADDRESS = 0x32;
const int RANGING_FREQUENCY_HZ = 15; // Sensor sampling is separate from the display interval.

// MODIFIES: sensor and the I2C bus.
// EFFECTS: Starts 8x8 ranging; returns false if any setting fails.
inline bool configureSensor(SparkFun_VL53L5CX &sensor) {
  return sensor.setResolution(ZONE_COUNT) &&
         sensor.setRangingFrequency(RANGING_FREQUENCY_HZ) &&
         sensor.startRanging();
}

inline int probeSensorAddress(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission();
}

// Probe the default and assigned addresses during startup diagnostics.
inline void printSensorAddresses() {
  const uint8_t addresses[] = {DEFAULT_SENSOR_ADDRESS, SENSOR_1_ADDRESS, SENSOR_2_ADDRESS};
  Serial.print("[I2C]");
  for (uint8_t address : addresses) {
    const int status = probeSensorAddress(address);
    Serial.print(" 0x");
    Serial.print(address, HEX);
    Serial.print('=');
    Serial.print(status == 0 ? "ACK" : "no");
    if (status != 0) {
      Serial.print('(');
      Serial.print(status);
      Serial.print(')');
    }
  }
  Serial.println();
}

// An ESP32 reset can leave a powered sensor at its assigned address.
inline uint8_t wakeSensorAddress(int shutdownPin, uint8_t address, bool logProgress) {
  digitalWrite(shutdownPin, HIGH);
  delay(200);
  if (logProgress) { printSensorAddresses(); }
  const bool atDefault = probeSensorAddress(DEFAULT_SENSOR_ADDRESS) == 0;
  const bool atAssigned = probeSensorAddress(address) == 0;
  if (atDefault == atAssigned) {
    Serial.print("Expected one LiDAR response at 0x29 or 0x");
    Serial.println(address, HEX);
    return 0;
  }
  return atAssigned ? address : DEFAULT_SENSOR_ADDRESS;
}

inline bool beginSensor(SparkFun_VL53L5CX &sensor, uint8_t address) {
  if (sensor.begin(address)) { return true; }
  Serial.print("Sensor begin failed: code=");
  Serial.print(static_cast<int>(sensor.lastError.lastErrorCode));
  Serial.print(" value=");
  Serial.println(sensor.lastError.lastErrorValue);
  return false;
}

inline bool wakeSensor(SparkFun_VL53L5CX &sensor, int shutdownPin,
                       uint8_t address, bool logProgress = false) {
  const uint8_t currentAddress = wakeSensorAddress(shutdownPin, address, logProgress);
  if (currentAddress == 0 || !beginSensor(sensor, currentAddress)) { return false; }
  if ((currentAddress != address && !sensor.setAddress(address)) || probeSensorAddress(address) != 0) {
    Serial.println("Sensor address change failed.");
    return false;
  }
  return true;
}

inline void holdBothSensors() {
  pinMode(LPN_PIN_1, OUTPUT);
  pinMode(LPN_PIN_2, OUTPUT);
  digitalWrite(LPN_PIN_1, LOW);
  digitalWrite(LPN_PIN_2, LOW);
  delay(200);
}

// A single LiDAR can keep its current address. Zero reports a setup failure.
inline uint8_t startSingleSensor(SparkFun_VL53L5CX &sensor) {
  holdBothSensors();
  Serial.printf("[setup] single LiDAR on LPn GPIO%d\r\n", LPN_PIN_1);
  const uint8_t address = wakeSensorAddress(LPN_PIN_1, SENSOR_1_ADDRESS, true);
  if (address == 0 || !beginSensor(sensor, address) || !configureSensor(sensor)) { return 0; }
  return address;
}

// MODIFIES: Both sensors, GPIO pins, and Wire.
// EFFECTS: Assigns separate addresses before starting either sensor.
inline bool startSensorPair(SparkFun_VL53L5CX &first,
                            SparkFun_VL53L5CX &second,
                            unsigned long busFrequency, bool startBus = true,
                            bool logProgress = false) {
  if (logProgress) { Serial.println("[setup] holding both LPn pins low"); }
  holdBothSensors();

  // LPn keeps the second sensor off the bus during the first address change.
  if (logProgress) { Serial.println("[setup] starting shared I2C bus"); }
  if (startBus && !Wire.begin(SDA_PIN, SCL_PIN)) {
    return false;
  }
  Wire.setClock(busFrequency);
  if (logProgress) { printSensorAddresses(); }
  if (logProgress) { Serial.println("[setup] L begin/address 0x30"); }
  if (!wakeSensor(first, LPN_PIN_1, SENSOR_1_ADDRESS, logProgress)) { return false; }
  if (logProgress) { Serial.println("[setup] R begin/address 0x32"); }
  if (!wakeSensor(second, LPN_PIN_2, SENSOR_2_ADDRESS, logProgress)) { return false; }
  if (logProgress) { Serial.println("[setup] L resolution/frequency/start"); }
  if (!configureSensor(first)) { return false; }
  if (logProgress) { Serial.println("[setup] R resolution/frequency/start"); }
  return configureSensor(second);
}

// Apply the same distance cutoff to the display and the detector.
inline bool validReading(const VL53L5CX_ResultsData &data, int zone) {
  const int status = data.target_status[zone];
  return data.nb_target_detected[zone] > 0 &&
         (status == 5 || status == 9) && data.distance_mm[zone] >= MIN_VALID_DISTANCE_MM;
}

inline void printFormattedDistance(int distance) {
  if (distance < 10) {
    Serial.print("   ");
  } else if (distance < 100) {
    Serial.print("  ");
  } else if (distance < 1000) {
    Serial.print(" ");
  }
  Serial.print(distance);
  Serial.print(' ');
}
} // namespace lidar
