#pragma once

#include "passageCounter.hpp"

namespace settings {
inline passage::CounterConfig passageSettings() {
  return passage::CounterConfig{};
}
const unsigned long I2C_FREQUENCY_HZ = 400000;
const std::uint32_t THERMAL_POLL_MS = 10; // Polling interval, not thermal frame rate.
const std::uint32_t STATUS_LOG_MS = 200;
}
