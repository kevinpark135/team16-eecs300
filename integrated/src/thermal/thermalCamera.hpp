#pragma once

#include "MLX90640_API.h"
#include <cstdint>

class ThermalCamera {
 public:
  // REQUIRES: The sketch has started the shared Wire bus.
  int begin();
  // EFFECTS: Returns 1 for a complete frame, 0 if pending, or a negative error.
  int poll(std::uint32_t now);
  const float *temperatures() const { return temp; }

 private:
  paramsMLX90640 calibration{};
  float temp[768] = {};
  int first_page = -1;
  std::uint32_t started_at = 0;
};
