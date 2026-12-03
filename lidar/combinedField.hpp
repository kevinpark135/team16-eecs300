#pragma once

#include "directionCounter.hpp"
#include <cstdint>

namespace lidar {
// Map the two rotated 8x8 views into the same coordinates used for detection.
inline int rawZone(int row, int column, bool leftSensor) {
  const int sensorRow = leftSensor ? column : 7 - column;
  const int sensorColumn = leftSensor ? 7 - row : row;
  return sensorRow * 8 + sensorColumn;
}

// Bits refer to rotated display columns 0..7, not raw sensor zone numbers.
struct FieldMask {
  std::uint8_t excluded[2][FIELD_HEIGHT] = {}; // Left/right, then display row.
};

class CombinedField {
 public:
  explicit CombinedField(FieldMask settings = {}, MultiObjectConfig counterSettings = {})
      : counter(counterSettings), mask(settings) {}
  MultiObjectCounter counter;
  bool cellEnabled(bool leftSensor, int row, int column) const {
    return (mask.excluded[leftSensor ? 0 : 1][row] & (1u << column)) == 0;
  }
  // Each combined observation needs a new frame from both sensors.
  // Discard an old half rather than treating a stopped sensor as an empty view.
  FrameEvents submit(bool leftSensor, const int rawDistances[],
                     const bool rawValid[], std::uint32_t now) {
    const int side = leftSensor ? 0 : 1;
    placeFrame(side, rawDistances, rawValid);
    const int otherSide = 1 - side;
    if (pendingSide != otherSide || now - pendingAt > PAIR_MAX_AGE_MS) {
      pendingSide = side;
      pendingAt = now;
      return FrameEvents{};
    }
    pendingSide = -1;
    return counter.processFrame(distances, valid, now);
  }

  // The backup sketch fills the left half of the field from one LiDAR.
  FrameEvents submitSingle(const int rawDistances[], const bool rawValid[], std::uint32_t now) {
    placeFrame(0, rawDistances, rawValid);
    return counter.processFrame(distances, valid, now);
  }

 private:
  void placeFrame(int side, const int rawDistances[], const bool rawValid[]) {
    for (int row = 0; row < FIELD_HEIGHT; ++row) {
      for (int column = 0; column < 8; ++column) {
        const int source = rawZone(row, column, side == 0);
        const int target = row * FIELD_WIDTH + side * 8 + column;
        distances[target] = rawDistances[source];
        valid[target] = rawValid[source] && cellEnabled(side == 0, row, column);
      }
    }
  }

  FieldMask mask;
  int distances[FIELD_CELLS] = {};
  bool valid[FIELD_CELLS] = {};
  int pendingSide = -1;
  std::uint32_t pendingAt = 0;
};
} // namespace lidar
