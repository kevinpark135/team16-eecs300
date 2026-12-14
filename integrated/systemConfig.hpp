#ifndef TEAM16_EECS300_INTEGRATED_SYSTEMCONFIG_HPP
#define TEAM16_EECS300_INTEGRATED_SYSTEMCONFIG_HPP

#include <stdint.h>

namespace settings {
/*
 * Times ending in _ms are in milliseconds. Polling checks for a new image.
 * The camera sets its own refresh rate in thermalCamera.cpp.
 */
const unsigned long i2c_hz = 400000;
const uint32_t thermal_poll_ms = 10;
const uint32_t log_ms = 200;
const uint32_t reboot_delay_ms = 750;

// Both timers start at the first crossing in a group.
const uint32_t group_ms = 200;    // Collect nearby crossings together.
const uint32_t window_ms = 2000;  // Deadline for the final decision.
const uint32_t thermal_fresh_ms = 1500;
const uint32_t lidar_fresh_ms = 500;
const int stable_frames = 2;      // Consecutive images with the same warm spot count.
const long initial_occupancy = 0; // People already inside at startup or reset.
} // namespace settings

#endif // TEAM16_EECS300_INTEGRATED_SYSTEMCONFIG_HPP
