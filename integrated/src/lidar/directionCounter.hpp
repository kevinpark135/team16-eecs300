#pragma once

#include "counterTypes.hpp"
#include <cmath>
#include <cstdint>

namespace lidar {
class MultiObjectCounter {
 public:
  static constexpr int CELL_COUNT = FIELD_WIDTH * FIELD_HEIGHT;
  static constexpr int MAX_REGIONS = CELL_COUNT / direction_counter::MIN_OBJECT_CELLS;
  explicit MultiObjectCounter(MultiObjectConfig settings = {}) : config(settings) {}

  bool isCalibrated() const { return calibrationFrame >= direction_counter::CALIBRATION_FRAMES; }
  unsigned long getInCount() const { return inCount; }
  unsigned long getOutCount() const { return outCount; }
  long getOccupancy() const { return static_cast<long>(inCount) - static_cast<long>(outCount); }
  // Preserve background and current passage states so visible objects do not restart.
  void resetCounts() { inCount = 0; outCount = 0; }
  int regionCount() const { return regions; } // All regions meeting the area threshold.
  int detectionCount() const {
    const int count = effectiveRegionCount();
    return count > MAX_OBJECTS ? MAX_OBJECTS : count;
  }
  int mergedCount() const { return mergedPairs; }
  int effectiveRegionCount() const { return regions - mergedPairs; }
  bool overflow() const { return effectiveRegionCount() > MAX_OBJECTS; }
  const Detection &detection(int index) const { return rawRegions[selected[index]]; }
  const ObjectTrack &track(int index) const { return tracks[index]; }
  bool hasProcessedFrame() const { return calibrationFrame > 0; }
  std::uint32_t lastFrameTime() const { return lastFrameAt; }
  // REQUIRES: cell is in [0, CELL_COUNT). Read-only background diagnostics.
  bool backgroundKnown(int cell) const {
    return isCalibrated() && baselineSamples[cell] >= direction_counter::CALIBRATION_FRAMES / 2;
  }
  bool cellIsForeground(int cell, int distance, bool valid) const {
    if (!isCalibrated() || !valid || distance < MIN_VALID_DISTANCE_MM) { return false; }
    if (backgroundKnown(cell)) { return baseline[cell] - distance >= direction_counter::OBJECT_DELTA_MM; }
    return distance <= direction_counter::MAX_OBJECT_DISTANCE_MM;
  }

  // REQUIRES: Both arrays contain CELL_COUNT entries; now is milliseconds.
  FrameEvents processFrame(const int distances[], const bool valid[], std::uint32_t now) {
    if (hasProcessedFrame() && now - lastFrameAt > config.frameTimeoutMs) { clearTracks(); }
    lastFrameAt = now;
    FrameEvents events;
    events.processed = true;
    regions = 0;
    mergedPairs = 0;
    if (!isCalibrated()) {
      learnBackground(distances, valid);
      return events;
    }
    for (int i = 0; i < MAX_OBJECTS; ++i) {
      if (tracks[i].active && now - tracks[i].lastSeenAt > config.frameTimeoutMs) {
        tracks[i] = ObjectTrack{};
      }
    }
    findRegions(distances, valid);
    if (config.mergeEnabled) { mergeRegions(); }
    selectDetections();
    // Extra regions cannot be resolved reliably by a two-object tracker.
    // Keep the largest two for diagnostics, but do not invent count events.
    if (overflow()) {
      for (int i = 0; i < MAX_OBJECTS; ++i) { miss(tracks[i]); }
      return events;
    }

    int assignment[MAX_OBJECTS] = {-1, -1};
    associate(now, assignment);
    // A single region that could belong to either track cannot prove identity.
    const bool ambiguousRegion = detectionCount() == 1 && tracks[0].active && tracks[1].active &&
        matchCost(tracks[0], detection(0), now) >= 0 && matchCost(tracks[1], detection(0), now) >= 0;
    bool used[MAX_OBJECTS] = {};
    for (int i = 0; i < MAX_OBJECTS; ++i) {
      if (!tracks[i].active) { continue; }
      if (assignment[i] < 0) {
        miss(tracks[i]);
      } else {
        used[assignment[i]] = true;
        observe(tracks[i], detection(assignment[i]), now, events, ambiguousRegion);
      }
    }
    for (int d = 0; d < detectionCount(); ++d) {
      if (used[d]) { continue; }
      for (int i = 0; i < MAX_OBJECTS; ++i) {
        if (tracks[i].active) { continue; }
        tracks[i] = ObjectTrack{};
        tracks[i].id = nextId++;
        observe(tracks[i], detection(d), now, events);
        break;
      }
    }
    return events;
  }

 private:
  void learnBackground(const int distances[], const bool valid[]) {
    for (int i = 0; i < CELL_COUNT; ++i) {
      if (valid[i] && distances[i] >= MIN_VALID_DISTANCE_MM) {
        baselineSum[i] += distances[i];
        ++baselineSamples[i];
      }
    }
    ++calibrationFrame;
    if (!isCalibrated()) { return; }
    for (int i = 0; i < CELL_COUNT; ++i) {
      if (backgroundKnown(i)) {
        baseline[i] = static_cast<float>(baselineSum[i]) / baselineSamples[i];
      }
    }
  }

  void findRegions(const int distances[], const bool valid[]) {
    bool foreground[CELL_COUNT];
    for (int i = 0; i < CELL_COUNT; ++i) {
      foreground[i] = cellIsForeground(i, distances[i], valid[i]);
    }
    int queue[CELL_COUNT];
    Detection smallRegion;
    int smallRegions = 0;
    // Consuming the mask marks cells as visited; each cell is queued only once.
    for (int start = 0; start < CELL_COUNT; ++start) {
      if (!foreground[start]) { continue; }
      Detection region;
      region.minX = region.maxX = start % FIELD_WIDTH;
      region.minY = region.maxY = start / FIELD_WIDTH;
      double sumX = 0.0, sumY = 0.0, totalWeight = 0.0, sumDistance = 0.0;
      int head = 0, tail = 0;
      queue[tail++] = start;
      foreground[start] = false;
      while (head < tail) {
        const int cell = queue[head++];
        const int x = cell % FIELD_WIDTH, y = cell / FIELD_WIDTH;
        const double weight = 1000.0 / (distances[cell] + 1.0);
        sumX += x * weight;
        sumY += y * weight;
        totalWeight += weight;
        sumDistance += distances[cell];
        ++region.cells;
        region.sensorMask |= x < FIELD_WIDTH / 2 ? 1u : 2u;
        if (x < region.minX) { region.minX = x; }
        if (x > region.maxX) { region.maxX = x; }
        if (y < region.minY) { region.minY = y; }
        if (y > region.maxY) { region.maxY = y; }
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (nx < 0 || nx >= FIELD_WIDTH || ny < 0 || ny >= FIELD_HEIGHT) { continue; }
            const int neighbor = ny * FIELD_WIDTH + nx;
            if (foreground[neighbor]) {
              foreground[neighbor] = false;
              queue[tail++] = neighbor;
            }
          }
        }
      }
      const bool eligibleSmallRegion = region.cells == direction_counter::SMALL_OBJECT_CELLS &&
          backgroundKnown(queue[0]) && backgroundKnown(queue[1]) &&
          distances[queue[0]] > direction_counter::SMALL_OBJECT_MIN_DISTANCE_MM &&
          distances[queue[1]] > direction_counter::SMALL_OBJECT_MIN_DISTANCE_MM;
      if (region.cells < direction_counter::MIN_OBJECT_CELLS && !eligibleSmallRegion) { continue; }
      region.x = static_cast<float>(sumX / totalWeight);
      region.y = static_cast<float>(sumY / totalWeight);
      region.distanceMm = static_cast<float>(sumDistance / region.cells);
      if (eligibleSmallRegion) {
        smallRegion = region;
        ++smallRegions;
      } else {
        rawRegions[regions++] = region;
      }
    }
    // A small region may continue one track in an otherwise clear doorway.
    if (regions == 0 && smallRegions == 1 && !(tracks[0].active && tracks[1].active)) {
      rawRegions[regions++] = smallRegion;
    }
  }

  int nearestTrack(const Detection &d) const {
    int best = -1;
    float bestCost = 0.0f;
    for (int i = 0; i < MAX_OBJECTS; ++i) {
      if (!tracks[i].active || !(tracks[i].detection.sensorMask & d.sensorMask)) { continue; }
      const float cost = matchCost(tracks[i], d, lastFrameAt);
      if (cost >= 0.0f && (best < 0 || cost < bestCost)) { best = i; bestCost = cost; }
    }
    return best;
  }

  void consolidateTracks(const Detection &left, const Detection &right) {
    int a = nearestTrack(left), b = nearestTrack(right);
    if (a < 0 || b < 0 || a == b) { return; }
    // Preserve the older identity and its crossing state, not a new third ID.
    if (tracks[b].id < tracks[a].id) { const int temp = a; a = b; b = temp; }
    tracks[a].passage.mergeDeparture(tracks[b].passage);
    tracks[a].requiresThermal = tracks[a].requiresThermal || tracks[b].requiresThermal;
    tracks[b] = ObjectTrack{};
  }

  // Duplicate observations have their own short history until they can share a track.
  enum PairState { EMPTY, CHECKING, RECHECKING, CONFIRMED };
  struct PairHistory {
    PairState state = EMPTY;
    Detection left, right;
    bool updated = false;
    int compatibleFrames = 0;
    int outsideHoldFrames = 0;
    int opposingFrames = 0;
    int opposingSign = 0;
    int missedFrames = 0;
    std::uint32_t lastMatchedAt = 0;
    EndpointConfirmation departure;
    std::uint32_t departureAt = 0;
  };

  bool mergeCandidate(const Detection &left, const Detection &right, bool keeping = false) const {
    const float center = (FIELD_WIDTH - 1) / 2.0f;
    const float band = keeping ? config.mergeKeepCenterHalfWidthCells : config.mergeCenterHalfWidthCells;
    const float yLimit = keeping ? config.mergeKeepMaxYDifferenceCells : config.mergeMaxYDifferenceCells;
    const float distanceLimit = keeping ? config.mergeKeepMaxDistanceDifferenceMm : config.mergeMaxDistanceDifferenceMm;
    return left.x >= center - band && right.x <= center + band &&
        std::fabs(left.y - right.y) <= yLimit &&
        std::fabs(left.distanceMm - right.distanceMm) <= distanceLimit;
  }

  static float separationSquared(const Detection &a, const Detection &b) {
    const float dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  int findPairHistory(const Detection &left, const Detection &right) const {
    int best = -1;
    float bestCost = 0.0f;
    const float limit = config.maxMatchDistanceCells * config.maxMatchDistanceCells;
    for (int i = 0; i < MAX_OBJECTS; ++i) {
      const auto &e = pairs[i];
      if (e.state == EMPTY || e.updated || lastFrameAt - e.lastMatchedAt > config.frameTimeoutMs) { continue; }
      const float a = separationSquared(left, e.left), b = separationSquared(right, e.right);
      if (a > limit || b > limit) { continue; }
      if (best < 0 || a + b < bestCost) { best = i; bestCost = a + b; }
    }
    return best;
  }

  int opposingMotion(const PairHistory &pair, const Detection &left, const Detection &right) const {
    if (pair.state == EMPTY || pair.missedFrames != 0) { return 0; }
    const float leftStep = left.y - pair.left.y;
    const float rightStep = right.y - pair.right.y;
    const float minStep = 0.25f;
    if (leftStep * rightStep >= 0.0f || std::fabs(leftStep) <= minStep || std::fabs(rightStep) <= minStep) {
      return 0;
    }
    return leftStep > 0.0f ? 1 : -1;
  }

  // Reuse the same endpoint confirmation as tracks. Keep the first proven departure
  // until this candidate merges or is reset, even if no track could be assigned yet.
  bool departureConfirmed(const PairHistory &pair) const {
    return pair.departure.candidateZone != UNKNOWN_ZONE && pair.departure.frames >= config.zoneConfirmFrames;
  }

  void mergePair(Detection &left, Detection &right, bool uncertain, PassageZone departure) {
    consolidateTracks(left, right);
    left = combine(left, right);
    if (uncertain) { left.mergeStatus = UNCERTAIN_MERGE; }
    left.departureZone = departure;
    right.cells = 0; // The right observation is now part of the left region.
    ++mergedPairs;
  }

  void checkPair(Detection &left, Detection &right) {
    int index = findPairHistory(left, right);
    if (index < 0) {
      for (int i = 0; i < MAX_OBJECTS; ++i) {
        if (pairs[i].state == EMPTY) { index = i; break; }
      }
      if (index < 0) { return; }
    }
    PairHistory &pair = pairs[index];
    const int opposingSign = opposingMotion(pair, left, right);
    if (opposingSign == 0 || opposingSign != pair.opposingSign) { pair.opposingFrames = 0; }
    if (opposingSign != 0 && pair.opposingFrames < config.mergeSeparationConfirmFrames) {
      ++pair.opposingFrames;
    }
    pair.opposingSign = opposingSign;
    if (pair.state == EMPTY) { pair.state = CHECKING; }
    pair.updated = true;
    pair.left = left;
    pair.right = right;
    pair.lastMatchedAt = lastFrameAt;
    pair.missedFrames = 0;

    const bool opposite = pair.opposingFrames >= config.mergeSeparationConfirmFrames;
    if (opposingSign != 0 && (pair.state != CONFIRMED || opposite)) {
      if (opposite) { pair.state = RECHECKING; }
      pair.compatibleFrames = 0;
      pair.departure.reset();
      return;
    }
    const bool keep = mergeCandidate(left, right, true);
    if (keep) { pair.outsideHoldFrames = 0; }
    else if (pair.state != RECHECKING) { ++pair.outsideHoldFrames; }
    if (pair.state == CONFIRMED) {
      if (keep || pair.outsideHoldFrames < config.mergeReleaseFrames) {
        mergePair(left, right, !keep || opposingSign != 0, UNKNOWN_ZONE);
        return;
      }
      pair.state = RECHECKING;
      pair.compatibleFrames = 0;
      pair.departure.reset();
      return;
    }
    if (pair.outsideHoldFrames >= config.mergeSeparationConfirmFrames) { pair.state = RECHECKING; }
    if (!mergeCandidate(left, right)) {
      pair.compatibleFrames = 0;
      if (!departureConfirmed(pair)) { pair.departure.reset(); }
      return;
    }
    if (!departureConfirmed(pair)) {
      const PassageZone zone = observedZone(left, config);
      if (zone != observedZone(right, config)) { pair.departure.reset(); }
      else if (pair.departure.observe(zone, config.zoneConfirmFrames)) { pair.departureAt = lastFrameAt; }
    }
    int needed = config.mergeConfirmFrames;
    if (pair.state == RECHECKING && config.mergeReevaluateFrames > needed) {
      needed = config.mergeReevaluateFrames;
    }
    if (++pair.compatibleFrames >= needed) {
      pair.state = CONFIRMED;
      pair.outsideHoldFrames = 0;
      PassageZone departure = UNKNOWN_ZONE;
      if (departureConfirmed(pair) && lastFrameAt - pair.departureAt <= config.frameTimeoutMs) {
        departure = pair.departure.candidateZone;
      }
      pair.departure.reset();
      mergePair(left, right, false, departure);
    } else if (pair.state == CHECKING) {
      left.mergeStatus = WAITING_FOR_MERGE;
      right.mergeStatus = WAITING_FOR_MERGE;
    }
  }

  static Detection combine(const Detection &a, const Detection &b) {
    Detection d;
    d.cells = a.cells + b.cells;
    d.x = (a.x * a.cells + b.x * b.cells) / d.cells;
    d.y = (a.y * a.cells + b.y * b.cells) / d.cells;
    d.distanceMm = (a.distanceMm * a.cells + b.distanceMm * b.cells) / d.cells;
    d.minX = a.minX < b.minX ? a.minX : b.minX;
    d.maxX = a.maxX > b.maxX ? a.maxX : b.maxX;
    d.minY = a.minY < b.minY ? a.minY : b.minY;
    d.maxY = a.maxY > b.maxY ? a.maxY : b.maxY;
    d.sensorMask = a.sensorMask | b.sensorMask;
    return d;
  }

  // A region touching both halves can continue the only confirmed pair's history.
  bool followSeamRegion(PairHistory &pair) {
    if (regions != 1 || rawRegions[0].sensorMask != 3) { return false; }
    const Detection &seam = rawRegions[0];
    const Detection previous = combine(pair.left, pair.right);
    const float radius = config.maxMatchDistanceCells;
    if (separationSquared(seam, previous) > radius * radius) { return false; }
    const float dx = seam.x - previous.x, dy = seam.y - previous.y;
    pair.left.x += dx; pair.right.x += dx;
    pair.left.y += dy; pair.right.y += dy;
    if (pair.left.x < 0) { pair.left.x = 0; }
    if (pair.left.x > FIELD_WIDTH / 2 - 1) { pair.left.x = FIELD_WIDTH / 2 - 1; }
    if (pair.right.x < FIELD_WIDTH / 2) { pair.right.x = FIELD_WIDTH / 2; }
    if (pair.right.x > FIELD_WIDTH - 1) { pair.right.x = FIELD_WIDTH - 1; }
    pair.lastMatchedAt = lastFrameAt;
    pair.missedFrames = 0;
    return true;
  }

  void ageUnmatchedPairs() {
    int confirmedCount = 0;
    for (const PairHistory &pair : pairs) {
      if (pair.state == CONFIRMED) { ++confirmedCount; }
    }
    for (PairHistory &pair : pairs) {
      if (pair.state == EMPTY || pair.updated) { continue; }
      pair.outsideHoldFrames = 0;
      pair.opposingFrames = 0;
      pair.opposingSign = 0;
      if (pair.state == CONFIRMED && confirmedCount == 1 && followSeamRegion(pair)) { continue; }
      if (pair.state != CONFIRMED || ++pair.missedFrames >= config.mergeReleaseFrames ||
          lastFrameAt - pair.lastMatchedAt > config.frameTimeoutMs) { pair = PairHistory{}; }
    }
  }

  enum PairPriority { CONFIRMED_PAIR, ENTRY_PAIR, HOLD_PAIR, OTHER_PAIR };
  struct PairScore {
    PairPriority priority = OTHER_PAIR;
    float distance = 0.0f;
  };

  PairScore scorePair(const Detection &left, const Detection &right) const {
    PairScore score;
    const int history = findPairHistory(left, right);
    if (history >= 0 && pairs[history].state == CONFIRMED) {
      score.priority = CONFIRMED_PAIR;
      score.distance = (separationSquared(left, pairs[history].left) +
                        separationSquared(right, pairs[history].right)) / 100.0f;
    } else {
      if (mergeCandidate(left, right)) { score.priority = ENTRY_PAIR; }
      else if (mergeCandidate(left, right, true)) { score.priority = HOLD_PAIR; }
      score.distance = std::fabs(left.y - right.y) +
                       std::fabs(left.distanceMm - right.distanceMm) / 1000.0f;
    }
    return score;
  }

  int bestPartner(int index) const {
    if (rawRegions[index].sensorMask == 3) { return -1; }
    const float tieTolerance = 0.0001f;
    int best = -1;
    PairScore bestScore;
    bool tied = false;
    for (int other = 0; other < regions; ++other) {
      const int leftIndex = rawRegions[index].sensorMask == 1 ? index : other;
      const int rightIndex = rawRegions[index].sensorMask == 1 ? other : index;
      const Detection &left = rawRegions[leftIndex];
      const Detection &right = rawRegions[rightIndex];
      if (left.sensorMask != 1 || right.sensorMask != 2) { continue; }
      const PairScore score = scorePair(left, right);
      if (best < 0 || score.priority < bestScore.priority ||
          (score.priority == bestScore.priority && score.distance < bestScore.distance - tieTolerance)) {
        best = other;
        bestScore = score;
        tied = false;
      } else if (score.priority == bestScore.priority &&
                 std::fabs(score.distance - bestScore.distance) <= tieTolerance) {
        tied = true;
      }
    }
    if (tied) { return -1; }
    return best;
  }
  void mergeRegions() {
    for (PairHistory &pair : pairs) { pair.updated = false; }
    int partners[MAX_REGIONS];
    for (int i = 0; i < regions; ++i) { partners[i] = bestPartner(i); }
    // Only mutual partners are processed. Each region can appear in one pair.
    for (int i = 0; i < regions; ++i) {
      const int j = partners[i];
      if (rawRegions[i].sensorMask == 1 && j >= 0 && partners[j] == i) {
        checkPair(rawRegions[i], rawRegions[j]);
      }
    }
    ageUnmatchedPairs();
  }

  void selectDetections() {
    int largest = -1, secondLargest = -1;
    for (int i = 0; i < regions; ++i) {
      const int cells = rawRegions[i].cells;
      if (cells == 0) { continue; }
      if (largest < 0 || cells > rawRegions[largest].cells) {
        secondLargest = largest;
        largest = i;
      } else if (secondLargest < 0 || cells > rawRegions[secondLargest].cells) {
        secondLargest = i;
      }
    }
    selected[0] = largest;
    selected[1] = secondLargest;
  }

  float matchCost(const ObjectTrack &track, const Detection &d, std::uint32_t now) const {
    const float elapsed = static_cast<float>(now - track.lastSeenAt);
    const float px = track.detection.x + track.velocityX * elapsed;
    const float py = track.detection.y + track.velocityY * elapsed;
    const float dx = d.x - px, dy = d.y - py;
    const float cost = dx * dx + dy * dy;
    const float lastDx = d.x - track.detection.x, lastDy = d.y - track.detection.y;
    const float limit = config.maxMatchDistanceCells;
    // A briefly hidden object may stop instead of following its old velocity.
    // Keep prediction for ranking, but also allow a return near the last sighting.
    return cost <= limit * limit || lastDx * lastDx + lastDy * lastDy <= limit * limit
        ? cost : -1.0f;
  }

  void associate(std::uint32_t now, int result[]) const {
    int bestMatches = -1;
    float bestCost = 0.0f;
    // Enumerate both assignments, including leaving a track unmatched.
    for (int first = -1; first < detectionCount(); ++first) {
      for (int second = -1; second < detectionCount(); ++second) {
        if (first >= 0 && first == second) { continue; }
        const int choices[MAX_OBJECTS] = {first, second};
        bool allowed = true;
        int matches = 0;
        float totalCost = 0.0f;
        for (int i = 0; i < MAX_OBJECTS; ++i) {
          if (choices[i] < 0) { continue; }
          if (!tracks[i].active) { allowed = false; break; }
          const float cost = matchCost(tracks[i], detection(choices[i]), now);
          if (cost < 0.0f) { allowed = false; break; }
          ++matches;
          totalCost += cost;
        }
        if (allowed && (matches > bestMatches || (matches == bestMatches && totalCost < bestCost))) {
          bestMatches = matches;
          bestCost = totalCost;
          result[0] = first;
          result[1] = second;
        }
      }
    }
  }

  void miss(ObjectTrack &track) {
    if (!track.active) { return; }
    track.passage.endpoint.reset();
    track.passage.breakObservedPath();
    if (++track.missedFrames >= direction_counter::LOST_RESET_FRAMES) { track = ObjectTrack{}; }
  }

  void observe(ObjectTrack &track, const Detection &d, std::uint32_t now, FrameEvents &events,
               bool ambiguousRegion = false) {
    if (track.active && track.missedFrames == 0 && now != track.lastSeenAt) {
      const float elapsed = static_cast<float>(now - track.lastSeenAt);
      track.velocityX = (d.x - track.detection.x) / elapsed;
      track.velocityY = (d.y - track.detection.y) / elapsed;
    } else { track.velocityX = track.velocityY = 0.0f; }
    track.detection = d;
    track.lastSeenAt = now;
    track.missedFrames = 0;
    track.active = true;
    const bool clearObservation = !d.mergePending() && !ambiguousRegion;
    if (!clearObservation) { track.passage.breakObservedPath(); }
    if (!d.endpointTrusted()) {
      track.passage.endpoint.reset();
      return;
    }
    // The merger can carry a confirmed endpoint from before consolidation.
    if (track.passage.anchorZone == UNKNOWN_ZONE) {
      track.passage.anchorZone = d.departureZone;
    }
    const PassageZone zone = observedZone(d, config);
    const direction_counter::Direction direction = track.passage.observe(
        zone, config.zoneConfirmFrames, !d.mergePending());
    const bool observedFullPath = clearObservation && track.passage.observePath(zone, config.zoneConfirmFrames);
    const bool smallObservation = d.cells == direction_counter::SMALL_OBJECT_CELLS;
    if (smallObservation) { track.requiresThermal = true; }
    if (direction != direction_counter::NONE && (!track.requiresThermal || observedFullPath)) {
      if (direction == direction_counter::RIGHT) { ++inCount; ++events.in; }
      else { ++outCount; ++events.out; }
      CrossingEvent &crossing = events.crossings[events.crossingCount++];
      crossing.sequence = nextCrossingSequence++;
      crossing.trackId = track.id;
      crossing.direction = direction;
      crossing.observedFullPath = observedFullPath;
      crossing.requiresThermal = track.requiresThermal;
      crossing.departureAt = track.departureAt;
    }
    // A confirmed endpoint starts the next passage, including a genuine return.
    if (clearObservation && zone != UNKNOWN_ZONE && zone == track.passage.anchorZone &&
        track.passage.endpoint.frames >= config.zoneConfirmFrames) {
      track.requiresThermal = smallObservation;
      track.departureAt = now;
    }
  }

  void clearTracks() {
    for (int i = 0; i < MAX_OBJECTS; ++i) {
      tracks[i] = ObjectTrack{};
      pairs[i] = PairHistory{};
    }
  }

  MultiObjectConfig config;
  std::uint32_t baselineSum[CELL_COUNT] = {};
  int baselineSamples[CELL_COUNT] = {};
  float baseline[CELL_COUNT] = {};
  int calibrationFrame = 0;
  Detection rawRegions[MAX_REGIONS];
  PairHistory pairs[MAX_OBJECTS];
  int mergedPairs = 0;
  int selected[MAX_OBJECTS] = {-1, -1};
  int regions = 0;
  ObjectTrack tracks[MAX_OBJECTS];
  std::uint32_t nextId = 1;
  std::uint32_t nextCrossingSequence = 1;
  std::uint32_t lastFrameAt = 0;
  unsigned long inCount = 0;
  unsigned long outCount = 0;
};
} // namespace lidar
