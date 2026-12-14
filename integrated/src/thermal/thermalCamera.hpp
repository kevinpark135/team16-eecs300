#ifndef TEAM16_EECS300_INTEGRATED_SRC_THERMAL_THERMALCAMERA_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_THERMAL_THERMALCAMERA_HPP

#include "MLX90640_API.h"
#include <stdint.h>

/*
 * The camera sends half an image at a time. Keep the first half here
 * so the sketch can do other work while it waits for the second half.
 */
class ThermalCamera {
 public:
  // REQUIRES: The sketch has started the shared Wire bus.
  int begin();
  // EFFECTS: Returns 1 for a complete frame, 0 if pending, or a negative error.
  int poll(uint32_t now);
  /*
   * Read these 32x24 temperatures in Celsius after poll() returns 1.
   * The next image reuses the same array, so process it before polling again.
   */
  const float *temperatures() const { return temp; }

 private:
  paramsMLX90640 calibration{};
  float temp[768] = {};
  int first_page = -1;
  uint32_t started_at = 0;
};

#endif // TEAM16_EECS300_INTEGRATED_SRC_THERMAL_THERMALCAMERA_HPP
