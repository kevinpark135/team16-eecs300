#ifndef TEAM16_EECS300_INTEGRATED_SRC_LIDAR_LIDARCOMMON_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_LIDAR_LIDARCOMMON_HPP

#include <Wire.h>
#include "directionSettings.hpp"
#include "sparkfun/SparkFun_VL53L5CX_Library.h"

namespace lidar {
// LiDAR and thermal share the I2C bus.
const int sda_pin = 21;
const int scl_pin = 22;
const int lpn_pin = 19; // Right LiDAR header.
const uint8_t default_address = 0x29;
const uint8_t assigned_address = 0x32;
const int ranging_hz = 15; // Sensor sampling is separate from the display interval.

// REQUIRES: Wire is running. An ESP32 reset can leave the sensor at either address.
inline bool probe(uint8_t address) {
  Wire.beginTransmission(address);
  const int result = Wire.endTransmission();
  Serial.printf(" 0x%X=", address);
  if (result == 0) { Serial.print("ACK"); }
  else { Serial.printf("no(%d)", result); }
  return result == 0;
}

inline bool begin_sensor(SparkFun_VL53L5CX &sensor) {
  // LPn controls the LiDAR's I2C connection. Bring it back up before probing.
  pinMode(lpn_pin, OUTPUT);
  digitalWrite(lpn_pin, LOW);
  delay(200);
  Serial.printf("[setup] single LiDAR on LPn GPIO%d\r\n", lpn_pin);
  digitalWrite(lpn_pin, HIGH);
  delay(200);

  Serial.print("[I2C]");
  const bool at_default = probe(default_address);
  const bool at_assigned = probe(assigned_address);
  Serial.println();
  /*
   * With one LiDAR, exactly one address should answer. Equal results mean
   * either both addresses answered or neither did.
   */
  if (at_default == at_assigned) {
    Serial.println("Expected one LiDAR response at 0x29 or 0x32");
    return false;
  }
  const uint8_t address = at_default ? default_address : assigned_address;
  if (!sensor.begin(address)) {
    Serial.print("Sensor begin failed: code=");
    Serial.print(static_cast<int>(sensor.lastError.lastErrorCode));
    Serial.print(" value=");
    Serial.println(sensor.lastError.lastErrorValue);
    return false;
  }
  return sensor.setResolution(zone_count) && sensor.setRangingFrequency(ranging_hz) &&
         sensor.startRanging();
}

/*
 * A distance alone can be misleading. Check that the sensor found a target
 * and reported one of the two status codes we accept for that reading.
 */
inline bool valid_reading(const VL53L5CX_ResultsData &data, int zone) {
  const int status = data.target_status[zone];
  return data.nb_target_detected[zone] > 0 &&
         (status == 5 || status == 9) && data.distance_mm[zone] >= min_distance_mm;
}

// The tracker and the serial grid share the last successful reading.
struct Frame {
  int distances[zone_count] = {};
  bool valid[zone_count] = {};

  void update(const VL53L5CX_ResultsData &data) {
    // cell is the position on the printed grid. zone is the sensor's index.
    for (int row = 0; row < grid_size; ++row) {
      for (int col = 0; col < grid_size; ++col) {
        const int cell = row * grid_size + col;
        const int zone = raw_zone(row, col);
        distances[cell] = data.distance_mm[zone];
        valid[cell] = valid_reading(data, zone);
      }
    }
  }
};
} // namespace lidar

#endif // TEAM16_EECS300_INTEGRATED_SRC_LIDAR_LIDARCOMMON_HPP
