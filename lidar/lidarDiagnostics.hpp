#pragma once

#include <Arduino.h>
#include "combinedField.hpp"

// UART adapter only; detection and counting do not depend on this class.
class LidarDiagnostics {
 public:
  bool enabled = false;

  void print(const lidar::CombinedField &field, std::uint32_t now) {
    if (!enabled || now - lastPrintAt < PRINT_INTERVAL_MS) { return; }
    lastPrintAt = now;
    const lidar::MultiObjectCounter &counter = field.counter;
    printDetections(counter);
    printTracks(counter);
  }

 private:
  static constexpr std::uint32_t PRINT_INTERVAL_MS = 500;
  std::uint32_t lastPrintAt = 0;

  const char *zoneName(lidar::PassageZone zone) const {
    if (zone == lidar::ZONE_A) { return "A"; }
    if (zone == lidar::ZONE_B) { return "B"; }
    return "MID/UNKNOWN";
  }

  void printDetections(const lidar::MultiObjectCounter &counter) const {
    for (int i = 0; i < counter.detectionCount(); ++i) {
      const lidar::Detection &d = counter.detection(i);
      Serial.printf("[detection %d] x=%.2f y=%.2f cells=%d mm=%.0f bounds=%d,%d..%d,%d pending=%d trusted=%d\n",
                    i, d.x, d.y, d.cells, d.distanceMm, d.minX, d.minY, d.maxX, d.maxY,
                    d.mergePending(), d.endpointTrusted());
    }
  }

  void printTracks(const lidar::MultiObjectCounter &counter) const {
    for (int i = 0; i < lidar::MAX_OBJECTS; ++i) {
      const lidar::ObjectTrack &track = counter.track(i);
      if (!track.active) { continue; }
      Serial.printf("[track %lu] observed=%d x=%.2f y=%.2f anchor=%s candidate=%s missed=%d pending=%d trusted=%d\n",
                    static_cast<unsigned long>(track.id), track.observed(), track.detection.x, track.detection.y,
                    zoneName(track.passage.anchorZone), zoneName(track.passage.endpoint.candidateZone),
                    track.missedFrames, track.detection.mergePending(), track.detection.endpointTrusted());
    }
  }

};
