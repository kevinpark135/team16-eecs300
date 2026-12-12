#pragma once

#include <cstdint>

namespace settings {
using namespace std;

const unsigned long i2c_hz = 400000;
const uint32_t thermal_poll_ms = 10;
const uint32_t log_ms = 200;
const uint32_t reboot_delay_ms = 750;

const uint32_t group_ms = 200;    // Collect nearby crossings together.
const uint32_t window_ms = 2000;  // Wait for thermal confirmation.
const uint32_t thermal_fresh_ms = 1500;
const uint32_t lidar_fresh_ms = 500;
const int stable_frames = 2;
const long initial_occupancy = 0;
} // namespace settings
