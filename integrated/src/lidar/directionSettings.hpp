#pragma once

#include <cstdint>

namespace direction_counter {
// Shared with the integration event consumer and legacy host tests.
const int GRID_SIZE = 8;
const int ZONE_COUNT = GRID_SIZE * GRID_SIZE;
const int CALIBRATION_FRAMES = 15;
const int OBJECT_DELTA_MM = 150;
const int MAX_OBJECT_DISTANCE_MM = 1200;
const int MIN_OBJECT_CELLS = 3;
const int SMALL_OBJECT_CELLS = 2;
const int SMALL_OBJECT_MIN_DISTANCE_MM = 600;
const int LOST_RESET_FRAMES = 5;
enum Direction { NONE, LEFT, RIGHT };
}

namespace lidar {
const int FIELD_WIDTH = 16;
const int FIELD_HEIGHT = 8;
const int FIELD_CELLS = FIELD_WIDTH * FIELD_HEIGHT;
const int MAX_OBJECTS = 2;
// Ignore near-zero readings seen in the empty doorway.
const int MIN_VALID_DISTANCE_MM = 30;
const std::uint32_t PAIR_MAX_AGE_MS = 100;

struct MultiObjectConfig {
  std::uint32_t frameTimeoutMs = 500;
  float maxMatchDistanceCells = 5.0f;
  // Entry limits and wider hold limits for a confirmed duplicate pair.
  bool mergeEnabled = true;
  float mergeCenterHalfWidthCells = 4.0f;
  float mergeMaxYDifferenceCells = 1.0f;
  float mergeMaxDistanceDifferenceMm = 150.0f;
  int mergeConfirmFrames = 2;
  float mergeKeepCenterHalfWidthCells = 5.0f;
  float mergeKeepMaxYDifferenceCells = 1.5f;
  float mergeKeepMaxDistanceDifferenceMm = 225.0f;
  int mergeReleaseFrames = 3;
  int mergeSeparationConfirmFrames = 2;
  int mergeReevaluateFrames = 4;
  float zoneAEnd = 2.0f;
  float zoneBStart = 5.0f;
  int zoneConfirmFrames = 1;
};

}
