#include "thermalCamera.hpp"
#include <Arduino.h>
#include <Wire.h>
#include <cmath>

using namespace std;

namespace {
const uint8_t sensor_address = 0x33;
const uint8_t refresh_rate = 0x04;
const float emissivity = 0.95f;
const float ambient_shift_c = 8.0f;
const uint32_t subpage_timeout_ms = 1000;
}

int ThermalCamera::begin() {
  /*
   * The camera stores factory settings in memory called EEPROM. The library
   * uses them to turn raw readings into temperatures. BlobDetector learns
   * the temperature of the empty doorway separately.
   */
  delay(100);
  uint16_t eeprom[832];
  int status = MLX90640_DumpEE(sensor_address, eeprom);
  if (status != 0) {
    Wire.beginTransmission(sensor_address);
    const unsigned int probe = Wire.endTransmission();
    Serial.printf("[thermal] EEPROM read failed: %d, address 0x33 probe: %u (0=ACK)\n", status, probe);
    return status;
  }
  status = MLX90640_ExtractParameters(eeprom, &calibration);
  if (status != 0) {
    Serial.printf("[thermal] EEPROM parameter extraction failed: %d\n", status);
    return status;
  }
  status = MLX90640_SetRefreshRate(sensor_address, refresh_rate);
  if (status != 0) {
    Serial.printf("[thermal] Refresh rate setup failed: %d\n", status);
    return status;
  }
  const int actual_rate = MLX90640_GetRefreshRate(sensor_address);
  if (actual_rate < 0) {
    Serial.printf("[thermal] Refresh rate readback failed: %d\n", actual_rate);
    return actual_rate;
  }
  if (actual_rate != refresh_rate) { return -2; }
  return 0;
}

int ThermalCamera::poll(uint32_t now) {
  // Discard an old half-image so we do not mix two scenes far apart in time.
  if (first_page >= 0 && now - started_at >= subpage_timeout_ms) {
    first_page = -1;
    return -10;
  }

  uint16_t frame[834];
  const int page = MLX90640_TryGetFrameData(sensor_address, frame);
  // Pages 0 and 1 contain pixels. Code 2 means the next page is still pending.
  if (page == 2) { return 0; }
  if (page < 0) {
    first_page = -1;
    return page;
  }

  // Each subpage supplies half the pixels. Repeated pages update only that half.
  if (first_page < 0) {
    first_page = page;
    started_at = now;
    /*
     * A missing pixel stays NaN (no usable number) instead of keeping its
     * temperature from the previous image.
     */
    for (float &value : temp) { value = NAN; }
  }
  const float ambient = MLX90640_GetTa(frame, &calibration);
  MLX90640_CalculateTo(frame, &calibration, emissivity, ambient - ambient_shift_c, temp);
  if (page == first_page) { return 0; }
  first_page = -1;
  return 1;
}
