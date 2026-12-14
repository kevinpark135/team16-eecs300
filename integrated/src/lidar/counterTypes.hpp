#ifndef TEAM16_EECS300_INTEGRATED_SRC_LIDAR_COUNTERTYPES_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_LIDAR_COUNTERTYPES_HPP

#include "directionSettings.hpp"

namespace lidar {
enum class Direction { None, Exit, Enter };
enum class Zone { Unknown, A, Middle, B };
enum class Path { Incomplete, AtEndpoint, ThroughMiddle };

// One patch of cells in one frame. Its center can lie between cells.
struct Detection {
  float x = 0;
  float y = 0;
  int cells = 0;

  Zone zone() const {
    if (y <= zone_a_end) {
      return Zone::A;
    }
    if (y >= zone_b_start) {
      return Zone::B;
    }
    return Zone::Middle;
  }
};

const int no_match = -1;

// Each index tells us which detection belongs to that track in this frame.
struct MatchResult {
  int object_index[max_objects] = {no_match, no_match};
  bool ambiguous = false; // Both tracks could match the only detection.
};

/*
 * A trip between opposite ends of the grid, ready for PassageCounter to check.
 * A return trip gets a new sequence number but can keep the same track ID.
 */
struct Crossing {
  uint32_t sequence = 0;
  uint32_t track_id = 0;
  Direction direction = Direction::None;
  bool full_path = false;
  bool used_small_patch = false; // A two-cell patch requires a separate camera check.
  uint32_t departure_time = 0;
};

// Only the first count entries are crossings completed in this frame.
struct FrameEvents {
  int count = 0;
  Crossing crossings[max_objects];
};

// A track links detections across frames. ID zero marks an unused slot.
struct Track {
  uint32_t id = 0;
  Detection last_position;
  int missed_frames = 0;
  uint32_t last_seen = 0;
  float vx = 0, vy = 0; // Cells per millisecond.
  Zone start_zone = Zone::Unknown;
  Path path_status = Path::Incomplete;
  bool used_small_patch = false;
  uint32_t departure_time = 0;

  bool active() const { return id != 0; }

  void miss() {
    if (!active()) {
      return;
    }
    /*
     * Keep the starting side through a short gap. We can still tell which way
     * the object went, but we lost sight of part of its path.
     */
    path_status = Path::Incomplete;
    ++missed_frames;
    if (missed_frames >= max_misses) {
      *this = Track{};
    }
  }

  // Only consecutive sightings provide a velocity for the next prediction.
  void move_to(const Detection &position, uint32_t now) {
    vx = 0;
    vy = 0;
    if (last_position.cells > 0 && missed_frames == 0 && now != last_seen) {
      const float elapsed = now - last_seen;
      vx = (position.x - last_position.x) / elapsed;
      vy = (position.y - last_position.y) / elapsed;
    }
    last_position = position;
    last_seen = now;
    missed_frames = 0;
  }
};
} // namespace lidar

#endif // TEAM16_EECS300_INTEGRATED_SRC_LIDAR_COUNTERTYPES_HPP
