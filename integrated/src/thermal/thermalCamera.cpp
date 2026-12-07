#include "thermalCamera.hpp"
#include "MLX90640_I2C_Driver.h"
#include <Arduino.h>
#include <Wire.h>
#include <cmath>

using namespace std;

namespace {
const uint8_t SENSOR_ADDRESS = 0x33;
const uint8_t REFRESH_RATE = 0x04;
const float EMISSIVITY = 0.95f;
const float AMBIENT_SHIFT_C = 8.0f;
const uint32_t SUBPAGE_TIMEOUT_MS = 1000;
}

int ThermalCamera::begin() {
  // The shared bus has already been configured by the integrated sketch.
  delay(100);
  uint16_t eeprom[832];
  int status = MLX90640_DumpEE(SENSOR_ADDRESS, eeprom);
  if (status != 0) {
    Wire.beginTransmission(SENSOR_ADDRESS);
    const unsigned int probe = Wire.endTransmission();
    Serial.printf("[thermal] EEPROM read failed: %d, address 0x33 probe: %u (0=ACK)\n", status, probe);
    return status;
  }
  status = MLX90640_ExtractParameters(eeprom, &calibration);
  if (status != 0) {
    Serial.printf("[thermal] EEPROM parameter extraction failed: %d\n", status);
    return status;
  }
  status = MLX90640_SetRefreshRate(SENSOR_ADDRESS, REFRESH_RATE);
  if (status != 0) {
    Serial.printf("[thermal] Refresh rate setup failed: %d\n", status);
    return status;
  }
  const int actualRate = MLX90640_GetRefreshRate(SENSOR_ADDRESS);
  if (actualRate < 0) {
    Serial.printf("[thermal] Refresh rate readback failed: %d\n", actualRate);
    return actualRate;
  }
  if (actualRate != REFRESH_RATE) { return -2; }
  return 0;
}

int ThermalCamera::poll(uint32_t now) {
  if (collecting && now - startedAt >= SUBPAGE_TIMEOUT_MS) {
    collecting = false;
    received[0] = false;
    received[1] = false;
    return -10;
  }
  uint16_t frame[834];
  const int subpage = MLX90640_TryGetFrameData(SENSOR_ADDRESS, frame);
  if (subpage == 2) { return 0; }
  if (subpage < 0) {
    collecting = false;
    received[0] = false;
    received[1] = false;
    return subpage;
  }
  if (!collecting) {
    collecting = true;
    startedAt = now;
    received[0] = false;
    received[1] = false;
    // Missing or uncomputed pixels stay invalid, never become artificial cold data.
    for (int i = 0; i < 768; ++i) { temperatureC[i] = NAN; }
  }
  const float ambient = MLX90640_GetTa(frame, &calibration);
  MLX90640_CalculateTo(frame, &calibration, EMISSIVITY,
                       ambient - AMBIENT_SHIFT_C, temperatureC);
  received[subpage] = true;
  if (!received[0] || !received[1]) { return 0; }
  collecting = false;
  return 1;
}
