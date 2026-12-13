#pragma once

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
    if (y <= zone_a_end) { return Zone::A; }
    if (y >= zone_b_start) { return Zone::B; }
    return Zone::Middle;
  }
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
  bool needs_heat = false;
  uint32_t departure_at = 0;
};

// Only the first count entries are crossings completed in this frame.
struct FrameEvents {
  int count = 0;
  Crossing crossings[max_objects];
};

// A track links detections across frames. ID zero marks an unused slot.
struct Track {
  uint32_t id = 0;
  Detection last;
  int misses = 0;
  uint32_t last_seen = 0;
  float vx = 0, vy = 0; // Cells per millisecond.
  Zone start = Zone::Unknown;
  Path path = Path::Incomplete;
  bool needs_heat = false;
  uint32_t departure_at = 0;

  bool active() const { return id != 0; }

  void miss() {
    if (!active()) { return; }
    /*
     * Keep the starting side through a short gap. We can still tell which way
     * the object went, but we lost sight of part of its path.
     */
    path = Path::Incomplete;
    ++misses;
    if (misses >= max_misses) { *this = Track{}; }
  }

  // Only consecutive sightings provide a velocity for the next prediction.
  void move_to(const Detection &pos, uint32_t now) {
    vx = 0;
    vy = 0;
    if (last.cells > 0 && misses == 0 && now != last_seen) {
      const float elapsed = now - last_seen;
      vx = (pos.x - last.x) / elapsed;
      vy = (pos.y - last.y) / elapsed;
    }
    last = pos;
    last_seen = now;
    misses = 0;
  }
};
} // namespace lidar
