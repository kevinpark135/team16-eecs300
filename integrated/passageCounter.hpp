#pragma once

#include "src/lidar/directionCounter.hpp"
#include <cstdint>

namespace passage {
struct CounterConfig {
  std::uint32_t groupMs = 200;
  std::uint32_t windowMs = 2000;
  std::uint32_t thermalFreshMs = 1500;
  std::uint32_t lidarFreshMs = 500;
  int stableThermalFrames = 2;
  long initialOccupancy = 0;
};

// Queue completed LiDAR passages; thermal counts validate, never create directions.
class PassageCounter {
 public:
  explicit PassageCounter(CounterConfig settings = {}) : config(settings) {}
  unsigned long entries() const { return entryCount; }
  unsigned long exits() const { return exitCount; }
  unsigned long rejected() const { return rejectedCount; }
  long occupancy() const {
    return config.initialOccupancy + static_cast<long>(entryCount) - static_cast<long>(exitCount);
  }
  int pending() const {
    int count = 0;
    for (const auto &group : groups) { if (group.active) { ++count; } }
    return count;
  }
  int thermalCount(std::uint32_t now) const {
    return thermalFresh(now) ? stableCount : -1;
  }

  // Clear queued decisions too, but keep the thermal model and sequence watermark.
  void resetCounts() {
    entryCount = exitCount = rejectedCount = 0;
    for (auto &group : groups) { group = Group{}; }
    positiveSeen[0] = positiveSeen[1] = false;
  }

  void thermalFrame(int count, bool valid, std::uint32_t now) {
    if (!thermalFresh(now)) { candidateFrames = 0; }
    thermalAt = now;
    thermalSeen = true;
    thermalValid = valid && count >= 0;
    if (!thermalValid) { candidateFrames = 0; stableCount = -1; return; }
    if (count != candidateCount) { candidateCount = count; candidateFrames = 0; }
    if (candidateFrames < config.stableThermalFrames) { ++candidateFrames; }
    stableCount = candidateFrames >= config.stableThermalFrames ? count : -1;
    if (stableCount == 1 || stableCount == 2) {
      const int index = stableCount - 1;
      positiveSeen[index] = true;
      positiveAt[index] = now;
    }
  }

  void lidarFrame(const lidar::FrameEvents &events, bool valid, std::uint32_t now) {
    if (!events.processed) { return; }
    lidarSeen = true;
    lidarAt = now;
    lidarValid = valid;
    if (!valid) { return; }
    for (int i = 0; i < events.crossingCount && i < lidar::MAX_OBJECTS; ++i) {
      const auto &event = events.crossings[i];
      if (event.direction == direction_counter::NONE || event.trackId == 0) { continue; }
      // Sequence numbers distinguish a real round trip from a replayed frame.
      if (hasSequence && static_cast<std::int32_t>(event.sequence - lastSequence) <= 0) { continue; }
      hasSequence = true;
      lastSequence = event.sequence;
      if (!event.requiresThermal) {
        append(event, now);
        continue;
      }
      // Evidence recorded before this track departed cannot approve a two-cell path.
      const bool confirmed = thermalFresh(now) && candidateCount <= 1 && positiveSeen[0] &&
          now - positiveAt[0] <= config.thermalFreshMs &&
          static_cast<std::int32_t>(positiveAt[0] - event.departureAt) >= 0;
      if (!event.observedFullPath || !confirmed) {
        ++rejectedCount;
      } else if (event.direction == direction_counter::RIGHT) {
        ++entryCount;
      } else {
        ++exitCount;
      }
    }
  }

  // No global WAIT_CLEAR: an occupied view cannot lock out later passages.
  void update(std::uint32_t now) {
    for (auto &group : groups) {
      if (!group.active || now - group.startedAt < config.groupMs) { continue; }
      if (now - group.startedAt >= config.windowMs) {
        if (!group.conflicting && lidarFresh(now) && thermalFresh(now) &&
            candidateCount <= lidar::MAX_OBJECTS) {
          entryCount += group.fullPathIn;
          exitCount += group.fullPathOut;
          if (group.fullPathIn != group.in || group.fullPathOut != group.out) { ++rejectedCount; }
        } else { ++rejectedCount; }
        group = Group{};
        continue;
      }
      if (!lidarFresh(now) || !thermalFresh(now) || stableCount < 0 || stableCount > 2) { continue; }
      const int evidence = evidenceCount(group, now);
      if (group.conflicting || group.objectCount > evidence || evidence < 1) { continue; }
      entryCount += group.in;
      exitCount += group.out;
      group = Group{};
    }
  }

 private:
  static constexpr int MAX_GROUPS = 8;
  struct Group {
    bool active = false;
    bool conflicting = false;
    std::uint32_t startedAt = 0;
    std::uint32_t ids[lidar::MAX_OBJECTS] = {};
    int objectCount = 0;
    int in = 0;
    int out = 0;
    int fullPathIn = 0;
    int fullPathOut = 0;
  };

  bool thermalFresh(std::uint32_t now) const {
    return thermalSeen && thermalValid && now - thermalAt <= config.thermalFreshMs;
  }
  bool lidarFresh(std::uint32_t now) const {
    return lidarSeen && lidarValid && now - lidarAt <= config.lidarFreshMs;
  }
  int evidenceCount(const Group &group, std::uint32_t now) const {
    for (int count = 2; count >= 1; --count) {
      const int index = count - 1;
      if (!positiveSeen[index] || now - positiveAt[index] > config.thermalFreshMs) { continue; }
      const std::int32_t offset = static_cast<std::int32_t>(positiveAt[index] - group.startedAt);
      if (offset >= -static_cast<std::int32_t>(config.thermalFreshMs) &&
          offset < static_cast<std::int32_t>(config.windowMs)) { return count; }
    }
    return 0;
  }
  void append(const lidar::CrossingEvent &event, std::uint32_t now) {
    Group *target = nullptr;
    for (auto &group : groups) {
      if (group.active && now - group.startedAt < config.groupMs) { target = &group; break; }
    }
    if (target == nullptr) {
      for (auto &group : groups) {
        if (!group.active) {
          group = Group{};
          group.active = true;
          group.startedAt = now;
          target = &group;
          break;
        }
      }
    }
    if (target == nullptr) { ++rejectedCount; return; }
    bool known = false;
    for (int i = 0; i < target->objectCount; ++i) {
      if (target->ids[i] == event.trackId) { known = true; }
    }
    if (!known) {
      if (target->objectCount == lidar::MAX_OBJECTS) { target->conflicting = true; return; }
      target->ids[target->objectCount++] = event.trackId;
    }
    if (event.direction == direction_counter::RIGHT) {
      ++target->in;
      if (event.observedFullPath) { ++target->fullPathIn; }
    } else if (event.direction == direction_counter::LEFT) {
      ++target->out;
      if (event.observedFullPath) { ++target->fullPathOut; }
    }
  }

  CounterConfig config;
  Group groups[MAX_GROUPS];
  unsigned long entryCount = 0, exitCount = 0, rejectedCount = 0;
  bool thermalSeen = false, thermalValid = false;
  std::uint32_t thermalAt = 0;
  int candidateCount = -1, candidateFrames = 0, stableCount = -1;
  bool positiveSeen[2] = {};
  std::uint32_t positiveAt[2] = {};
  bool lidarSeen = false, lidarValid = false;
  std::uint32_t lidarAt = 0;
  bool hasSequence = false;
  std::uint32_t lastSequence = 0;
};
} // namespace passage
