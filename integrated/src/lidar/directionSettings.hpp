#pragma once

#include <cstdint>

namespace lidar {
using namespace std;

const int grid_size = 8;
const int zone_count = grid_size * grid_size;
const int max_objects = 2;
const int calibration_frames = 15;
const int min_distance_mm = 30;
const int min_rise_mm = 150;
const int max_distance_mm = 1200; // Used only if the floor distance is unknown.
const int min_cells = 3;
const int small_cells = 2;
const int small_min_mm = 600;

const float zone_a_end = 2.0f;
const float zone_b_start = 5.0f;
const float match_radius = 5.0f;
const int max_misses = 5;
const uint32_t track_timeout_ms = 500;

// Both the printed grid and tracker use this rotation. Raw left-to-right is OUT.
inline int raw_zone(int row, int col) {
  return col * grid_size + (grid_size - 1 - row);
}
} // namespace lidar
