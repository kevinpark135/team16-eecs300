#ifndef TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONCOUNTER_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONCOUNTER_HPP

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
      for (Track &track : tracks) {
        track.miss();
      }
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
    if (!calibrated()) {
      return;
    }
    for (int i = 0; i < zone_count; ++i) {
      if (floor_known(i)) {
        floor_mm[i] /= samples[i];
      }
    }
  }

  /*
   * Mark cells closer than the empty floor. Use a fixed distance where
   * too few startup readings were valid to learn the floor height.
   */
  void mark_foreground(const int distances[], const bool valid[], bool mask[]) const {
    for (int i = 0; i < zone_count; ++i) {
      if (!valid[i] || distances[i] < min_distance_mm) {
        mask[i] = false;
      } else if (floor_known(i)) {
        mask[i] = floor_mm[i] - distances[i] >= min_rise_mm;
      } else {
        mask[i] = distances[i] <= max_distance_mm;
      }
    }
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
    mark_foreground(distances, valid, mask);

    regions = 0;
    int small_count = 0;
    Detection small;
    int cells[zone_count];
    for (int i = 0; i < zone_count; ++i) {
      if (!mask[i]) {
        continue;
      }
      const int size = collect_region(mask, grid_size, grid_size, i, cells);
      if (size >= min_cells) {
        ++regions;
        if (overflow()) {
          return;
        }
        objects[regions - 1] = centroid(cells, size, distances);
      } else if (size == small_cells && distant_cell(cells[0], distances) &&
                 distant_cell(cells[1], distances)) {
        ++small_count;
        if (small_count == 1) {
          small = centroid(cells, size, distances);
        }
      }
    }

    // A lone two-cell patch may be a person. Ignore it when tracking two people.
    const bool only_one_small_patch = regions == 0 && small_count == 1;
    const bool both_tracks_active = tracks[0].active() && tracks[1].active();
    if (only_one_small_patch && !both_tracks_active) {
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
  float match_cost(const Track &track, const Detection &position, uint32_t now) const {
    if (!track.active()) {
      return -1;
    }

    const float elapsed = now - track.last_seen;
    const float predicted_x = track.last_position.x + track.vx * elapsed;
    const float predicted_y = track.last_position.y + track.vy * elapsed;
    const float dx = position.x - predicted_x;
    const float dy = position.y - predicted_y;
    const float prediction_error = dx * dx + dy * dy;

    const float last_dx = position.x - track.last_position.x;
    const float last_dy = position.y - track.last_position.y;
    const float distance_moved_squared = last_dx * last_dx + last_dy * last_dy;
    const float radius_squared = match_radius * match_radius;
    if (prediction_error <= radius_squared || distance_moved_squared <= radius_squared) {
      return prediction_error;
    }
    return -1;
  }

  /*
   * EFFECTS: Match as many tracks as possible. Break ties by choosing the
   *          smallest total prediction error. Unmatched tracks keep no_match.
   */
  MatchResult match_tracks(uint32_t now) const {
    MatchResult result;
    if (regions == 0) {
      return result;
    }

    float costs[max_objects][max_objects];
    for (int track = 0; track < max_objects; ++track) {
      for (int object = 0; object < regions; ++object) {
        costs[track][object] = match_cost(tracks[track], objects[object], now);
      }
    }

    result.ambiguous = regions == 1 && costs[0][0] >= 0 && costs[1][0] >= 0;
    int best_count = 0;
    float best_cost = 0;
    /*
     * Try one detection for each track. Both tracks can miss, but they
     * cannot use the same detection. A negative cost rules out a match.
     */
    for (int first = no_match; first < regions; ++first) {
      const float first_cost = first == no_match ? 0 : costs[0][first];
      if (first_cost < 0) {
        continue;
      }
      for (int second = no_match; second < regions; ++second) {
        if (first != no_match && first == second) {
          continue;
        }
        const float second_cost = second == no_match ? 0 : costs[1][second];
        if (second_cost < 0) {
          continue;
        }

        int matches = 0;
        if (first != no_match) {
          ++matches;
        }
        if (second != no_match) {
          ++matches;
        }
        const float total_cost = first_cost + second_cost;
        const bool wins_tiebreak = matches == best_count && total_cost < best_cost;
        if (matches > best_count || wins_tiebreak) {
          best_count = matches;
          best_cost = total_cost;
          result.object_index[0] = first;
          result.object_index[1] = second;
        }
      }
    }
    return result;
  }

  void update_tracks(uint32_t now, FrameEvents &events) {
    const MatchResult result = match_tracks(now);
    for (int i = 0; i < max_objects; ++i) {
      const int index = result.object_index[i];
      if (index == no_match) {
        tracks[i].miss();
      } else {
        observe(tracks[i], objects[index], now, result.ambiguous, events);
      }
    }

    for (int i = 0; i < regions; ++i) {
      const bool already_matched = i == result.object_index[0] || i == result.object_index[1];
      if (!already_matched) {
        start_track(objects[i], now, events);
      }
    }
  }

  // Give a new detection an ID only if a track slot is free.
  void start_track(const Detection &position, uint32_t now, FrameEvents &events) {
    for (Track &track : tracks) {
      if (track.active()) {
        continue;
      }
      track.id = next_id++;
      if (next_id == 0) {
        next_id = 1; // ID zero marks an unused slot.
      }
      observe(track, position, now, false, events);
      return;
    }
  }

  /*
   * A to B means entry and B to A means exit. A full path also requires
   * seeing the middle without losing track of the person.
   */
  void observe(Track &track, const Detection &position, uint32_t now,
               bool ambiguous, FrameEvents &events) {
    track.move_to(position, now);
    const bool small_patch = position.cells == small_cells;
    if (small_patch) {
      track.used_small_patch = true;
    }
    // A patch that could belong to either track breaks the full path.
    if (ambiguous) {
      track.path_status = Path::Incomplete;
    }

    const Zone zone = position.zone();
    if (zone == Zone::Middle) {
      if (track.path_status == Path::AtEndpoint) {
        track.path_status = Path::ThroughMiddle;
      }
      return;
    }

    const bool reached_other_side = track.start_zone != Zone::Unknown && track.start_zone != zone;
    const bool full_path = track.path_status == Path::ThroughMiddle;
    // A two-cell patch needs a full path here and a camera check in PassageCounter.
    const bool path_ok = !track.used_small_patch || full_path;
    if (reached_other_side && path_ok) {
      Crossing &crossing = events.crossings[events.count];
      crossing.sequence = next_sequence++;
      crossing.track_id = track.id;
      crossing.direction = zone == Zone::B ? Direction::Enter : Direction::Exit;
      crossing.full_path = full_path;
      crossing.used_small_patch = track.used_small_patch;
      crossing.departure_time = track.departure_time;
      ++events.count;
    }

    // Each endpoint can also start a return trip.
    track.start_zone = zone;
    if (!ambiguous) {
      track.path_status = Path::AtEndpoint;
      track.used_small_patch = small_patch;
      track.departure_time = now;
    }
  }
};
} // namespace lidar

#endif // TEAM16_EECS300_INTEGRATED_SRC_LIDAR_DIRECTIONCOUNTER_HPP
