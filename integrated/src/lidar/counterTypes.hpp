#pragma once

#include "directionSettings.hpp"

namespace lidar {
enum class Direction { None, Exit, Enter };
enum class Zone { Unknown, A, Middle, B };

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

struct Crossing {
  std::uint32_t sequence = 0;
  std::uint32_t track_id = 0;
  Direction direction = Direction::None;
  bool full_path = false;
  bool needs_heat = false;
  std::uint32_t departure_at = 0;
};

struct FrameEvents {
  int count = 0;
  Crossing crossings[max_objects];
};

struct Track {
  std::uint32_t id = 0;
  Detection last;
  int misses = 0;
  std::uint32_t last_seen = 0;
  float vx = 0, vy = 0; // Cells per millisecond.
  Zone start = Zone::Unknown;
  bool clear_start = false;
  bool saw_middle = false;
  bool needs_heat = false;
  std::uint32_t departure_at = 0;

  bool active() const { return id != 0; }

  void miss() {
    if (!active()) { return; }
    clear_start = false;
    saw_middle = false;
    if (++misses >= max_misses) { *this = Track{}; }
  }

  // Only consecutive sightings provide a velocity for the next prediction.
  void move_to(const Detection &pos, std::uint32_t now) {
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
