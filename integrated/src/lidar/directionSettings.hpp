#ifndef TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONSETTINGS_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONSETTINGS_HPP

#include <stdint.h>

namespace lidar {
/*
 * Each cell measures distance from the overhead sensor. A shorter distance
 * than the empty floor reading can mean someone is under the sensor.
 */
const int grid_size = 8;
const int zone_count = grid_size * grid_size;
const int max_objects = 2;
const int calibration_frames = 15;
const int min_distance_mm = 30;
const int min_rise_mm = 150;
const int max_distance_mm = 1200; // Used only if the floor distance is unknown.
// A two-cell patch needs extra checks because it could be a stray reading.
const int min_cells = 3;
const int small_cells = 2;
const int small_min_mm = 600;

/*
 * Rows run from 0 at the top of the printed grid to 7 at the bottom.
 * A to B counts as IN. B to A counts as OUT. The space between is the middle.
 */
const float zone_a_end = 2.0f;
const float zone_b_start = 5.0f;
const float match_radius = 5.0f;
// Drop a track after repeated misses or a long gap between readings.
const int max_misses = 5;
const uint32_t track_timeout_ms = 500;

// Both the printed grid and tracker use this rotation. Raw left-to-right is OUT.
inline int raw_zone(int row, int col) {
  return col * grid_size + (grid_size - 1 - row);
}
} // namespace lidar

#endif // TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONSETTINGS_HPP
