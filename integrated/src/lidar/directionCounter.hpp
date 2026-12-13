#pragma once

#include "../regions.hpp"
#include "counterTypes.hpp"
#include <algorithm>

namespace lidar {
using namespace std;

/*
 * Follow up to two objects. A crossing tells PassageCounter which way an
 * object went. PassageCounter decides whether to add it to the totals.
 */
class Tracker {
 public:
  bool calibrated() const { return frames >= calibration_frames; }
  bool overflow() const { return regions > max_objects; }
  int count() const { return min(regions, max_objects); }
  uint32_t last_frame_time() const { return last_frame; }

  /*
   * REQUIRES: Both arrays contain one rotated 8x8 frame in row order.
   * MODIFIES: Learns the floor first, then updates up to two tracks.
   * EFFECTS: Returns each completed crossing once. PassageCounter validates it.
   */
  FrameEvents process_frame(const int distances[], const bool valid[], uint32_t now) {
    FrameEvents events;
    last_frame = now;
    if (!calibrated()) {
      learn_floor(distances, valid);
      return events;
    }

    for (Track &track : tracks) {
      if (track.active() && now - track.last_seen > track_timeout_ms) {
        track = Track{};
      }
    }
    find_regions(distances, valid);
    if (overflow()) {
      // With more objects than tracks, choosing just two could mix up their paths.
      for (Track &track : tracks) { track.miss(); }
      return events;
    }
    update_tracks(now, events);
    return events;
  }

 private:
  int frames = 0;
  float floor_mm[zone_count] = {};
  int samples[zone_count] = {};
  int regions = 0;
  Detection objects[max_objects];
  Track tracks[max_objects];
  uint32_t next_id = 1;
  uint32_t next_sequence = 1;
  uint32_t last_frame = 0;

  bool floor_known(int cell) const {
    return samples[cell] >= calibration_frames / 2;
  }

  void learn_floor(const int distances[], const bool valid[]) {
    /*
     * Average each cell separately because the floor can be uneven and some
     * cells may miss readings during startup.
     */
    for (int i = 0; i < zone_count; ++i) {
      if (valid[i] && distances[i] >= min_distance_mm) {
        floor_mm[i] += distances[i];
        ++samples[i];
      }
    }
    ++frames;
    if (!calibrated()) { return; }
    for (int i = 0; i < zone_count; ++i) {
      if (floor_known(i)) { floor_mm[i] /= samples[i]; }
    }
  }

  bool foreground(int cell, int distance) const {
    /*
     * Compare with the same cell in the empty doorway. If too few readings
     * were usable at startup, fall back to a fixed distance from the sensor.
     */
    if (distance < min_distance_mm) { return false; }
    if (floor_known(cell)) { return floor_mm[cell] - distance >= min_rise_mm; }
    return distance <= max_distance_mm;
  }

  /*
   * The centroid is the center of a patch. Give closer cells more weight
   * so a low object at the edge has less effect on the center.
   */
  Detection centroid(const int cells[], int size, const int distances[]) const {
    double sum_x = 0, sum_y = 0, total = 0;
    for (int i = 0; i < size; ++i) {
      const int cell = cells[i];
      const double weight = 1000.0 / (distances[cell] + 1.0);
      sum_x += (cell % grid_size) * weight;
      sum_y += (cell / grid_size) * weight;
      total += weight;
    }
    return {static_cast<float>(sum_x / total), static_cast<float>(sum_y / total), size};
  }

  bool distant_cell(int cell, const int distances[]) const {
    return floor_known(cell) && distances[cell] > small_min_mm;
  }

  void find_regions(const int distances[], const bool valid[]) {
    bool mask[zone_count];
    for (int i = 0; i < zone_count; ++i) {
      mask[i] = valid[i] && foreground(i, distances[i]);
    }

    regions = 0;
    int small_count = 0;
    Detection small;
    int cells[zone_count];
    for (int i = 0; i < zone_count; ++i) {
      if (!mask[i]) { continue; }
      const int size = collect_region(mask, grid_size, grid_size, i, cells);
      if (size >= min_cells) {
        ++regions;
        if (overflow()) { return; }
        objects[regions - 1] = centroid(cells, size, distances);
      } else if (size == small_cells && distant_cell(cells[0], distances) &&
                 distant_cell(cells[1], distances)) {
        ++small_count;
        if (small_count == 1) { small = centroid(cells, size, distances); }
      }
    }
    // Admit one distant two-cell target only in an otherwise clear doorway.
    if (regions == 0 && small_count == 1 && !(tracks[0].active() && tracks[1].active())) {
      objects[0] = small;
      regions = 1;
    }
    if (regions == 2 && objects[1].cells > objects[0].cells) {
      swap(objects[0], objects[1]);
    }
  }

  /*
   * Estimate where the object should be using its last speed and direction.
   * A match can be near that estimate or near the last sighting if it stopped.
   * Smaller scores are better. A score of -1 rules out the match.
   */
  float match_cost(const Track &track, const Detection &pos, uint32_t now) const {
    if (!track.active()) { return -1; }
    const float elapsed = now - track.last_seen;
    const float dx = pos.x - (track.last.x + track.vx * elapsed);
    const float dy = pos.y - (track.last.y + track.vy * elapsed);
    const float last_dx = pos.x - track.last.x;
    const float last_dy = pos.y - track.last.y;
    const float cost = dx * dx + dy * dy;
    const float limit = match_radius * match_radius;
    if (cost <= limit || last_dx * last_dx + last_dy * last_dy <= limit) { return cost; }
    return -1;
  }

  /*
   * MODIFIES: match holds the chosen detection for each track, or -1 for a miss.
   * EFFECTS: Maximize matches, then minimize prediction error. Return true
   *          if both tracks could explain a single observation.
   */
  bool match_tracks(uint32_t now, int match[]) const {
    float costs[max_objects][max_objects];
    for (int i = 0; i < max_objects; ++i) {
      for (int j = 0; j < regions; ++j) {
        costs[i][j] = match_cost(tracks[i], objects[j], now);
      }
    }
    int best_count = -1;
    float best_cost = 0;
    /*
     * Try each choice for track 0 (a) and track 1 (b). A detection can
     * belong to only one track, but both tracks can miss at the same time.
     */
    for (int a = -1; a < regions; ++a) {
      const float cost_a = a < 0 ? 0 : costs[0][a];
      if (cost_a < 0) { continue; }
      for (int b = -1; b < regions; ++b) {
        if (a >= 0 && a == b) { continue; }
        const float cost_b = b < 0 ? 0 : costs[1][b];
        if (cost_b < 0) { continue; }
        const int matches = (a >= 0) + (b >= 0);
        const float cost = cost_a + cost_b;
        if (matches > best_count || (matches == best_count && cost < best_cost)) {
          best_count = matches;
          best_cost = cost;
          match[0] = a;
          match[1] = b;
        }
      }
    }
    return regions == 1 && costs[0][0] >= 0 && costs[1][0] >= 0;
  }

  void update_tracks(uint32_t now, FrameEvents &events) {
    int match[max_objects] = {-1, -1};
    const bool ambiguous = match_tracks(now, match);
    for (int i = 0; i < max_objects; ++i) {
      if (match[i] < 0) { tracks[i].miss(); }
      else { observe(tracks[i], objects[match[i]], now, ambiguous, events); }
    }
    // Give unmatched detections a new ID only if a track slot is free.
    for (int i = 0; i < regions; ++i) {
      if (i == match[0] || i == match[1]) { continue; }
      for (Track &track : tracks) {
        if (track.active()) { continue; }
        track.id = next_id++;
        if (next_id == 0) { next_id = 1; }
        observe(track, objects[i], now, false, events);
        break;
      }
    }
  }

  /*
   * Seeing A then B gives a direction. Seeing A, the middle, and B without
   * a gap also proves a full path. The same rule applies in reverse.
   * If two tracks could match one patch, we lose that proof.
   */
  void observe(Track &track, const Detection &pos, uint32_t now,
               bool ambiguous, FrameEvents &events) {
    track.move_to(pos, now);
    const bool small = pos.cells == small_cells;
    if (small) { track.needs_heat = true; }
    if (ambiguous) { track.path = Path::Incomplete; }

    const Zone zone = pos.zone();
    if (zone == Zone::Middle) {
      if (track.path == Path::AtEndpoint) { track.path = Path::ThroughMiddle; }
      return;
    }
    const bool crossed = track.start != Zone::Unknown && track.start != zone;
    const bool full_path = track.path == Path::ThroughMiddle;
    // A track that used a two-cell patch needs a full path and a camera check.
    if (crossed && (!track.needs_heat || full_path)) {
      const Direction direction = zone == Zone::B ? Direction::Enter : Direction::Exit;
      events.crossings[events.count++] = {next_sequence++, track.id, direction,
                                          full_path, track.needs_heat, track.departure_at};
    }

    // Each endpoint can also start a return trip.
    track.start = zone;
    if (!ambiguous) {
      track.path = Path::AtEndpoint;
      track.needs_heat = small;
      track.departure_at = now;
    }
  }
};
} // namespace lidar
