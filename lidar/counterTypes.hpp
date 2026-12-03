#pragma once

#include "directionSettings.hpp"

namespace lidar {
enum PassageZone { UNKNOWN_ZONE, ZONE_A, ZONE_B };

// Confirm an endpoint using consecutive actual observations.
struct EndpointConfirmation {
  PassageZone candidateZone = UNKNOWN_ZONE;
  int frames = 0;

  void reset() { candidateZone = UNKNOWN_ZONE; frames = 0; }
  bool observe(PassageZone zone, int requiredFrames) {
    if (zone == UNKNOWN_ZONE) { reset(); return false; }
    if (zone != candidateZone) { candidateZone = zone; frames = 0; }
    if (frames < requiredFrames) { ++frames; }
    return frames >= requiredFrames;
  }
};

struct PassageState {
  PassageZone anchorZone = UNKNOWN_ZONE;
  EndpointConfirmation endpoint;

  direction_counter::Direction observe(PassageZone zone, int requiredFrames, bool crossingAllowed) {
    if (!endpoint.observe(zone, requiredFrames) || zone == anchorZone) {
      return direction_counter::NONE;
    }
    if (anchorZone == UNKNOWN_ZONE) { anchorZone = zone; return direction_counter::NONE; }
    if (!crossingAllowed) { return direction_counter::NONE; }
    direction_counter::Direction direction = direction_counter::LEFT;
    if (anchorZone == ZONE_A) { direction = direction_counter::RIGHT; }
    anchorZone = zone;
    return direction;
  }

  void mergeDeparture(const PassageState &other) {
    if (anchorZone == UNKNOWN_ZONE) { anchorZone = other.anchorZone; }
    else if (other.anchorZone != UNKNOWN_ZONE && anchorZone != other.anchorZone) {
      anchorZone = UNKNOWN_ZONE;
    }
    endpoint.reset();
  }
};

enum MergeStatus { CLEAR, WAITING_FOR_MERGE, UNCERTAIN_MERGE };

struct Detection {
  float x = 0.0f;
  float y = 0.0f;
  float distanceMm = 0.0f;
  int cells = 0;
  int minX = 0, maxX = 0, minY = 0, maxY = 0;
  unsigned int sensorMask = 0; // 1=left, 2=right, 3=both.
  MergeStatus mergeStatus = CLEAR;
  PassageZone departureZone = UNKNOWN_ZONE;

  bool mergePending() const { return mergeStatus != CLEAR; }
  bool endpointTrusted() const { return mergeStatus != UNCERTAIN_MERGE; }
};

inline PassageZone observedZone(const Detection &d, const MultiObjectConfig &settings) {
  if (d.y <= settings.zoneAEnd) { return ZONE_A; }
  if (d.y >= settings.zoneBStart) { return ZONE_B; }
  return UNKNOWN_ZONE;
}

struct CrossingEvent {
  std::uint32_t sequence = 0;
  std::uint32_t trackId = 0;
  direction_counter::Direction direction = direction_counter::NONE;
};

struct FrameEvents {
  bool processed = false;
  int in = 0, out = 0;
  int crossingCount = 0;
  CrossingEvent crossings[MAX_OBJECTS];
};

struct ObjectTrack {
  bool active = false;
  std::uint32_t id = 0;
  Detection detection;
  int missedFrames = 0;
  std::uint32_t lastSeenAt = 0;
  float velocityX = 0.0f, velocityY = 0.0f; // Cells per millisecond; association only.
  PassageState passage;

  bool observed() const { return active && missedFrames == 0; }
};

}
