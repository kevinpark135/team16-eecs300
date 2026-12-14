#ifndef TEAM16_EECS300_INTEGRATED_PASSAGECOUNTER_HPP
#define TEAM16_EECS300_INTEGRATED_PASSAGECOUNTER_HPP

#include "src/lidar/counterTypes.hpp"
#include "systemConfig.hpp"

namespace passage {
/*
 * integrated.ino calls lidar_frame() and thermal_frame() as readings arrive.
 * Only LiDAR can start a crossing. The camera helps decide which ones to count.
 */
class PassageCounter {
 public:
  unsigned long entries() const { return in_count; }
  unsigned long exits() const { return out_count; }
  unsigned long rejected() const { return rejects; }
  // Keep this signed so the display can show more exits than entries.
  long occupancy() const {
    return settings::initial_occupancy + static_cast<long>(in_count) - static_cast<long>(out_count);
  }
  // PENDING counts groups waiting for a decision. A group can hold several trips.
  int pending() const {
    int count = 0;
    for (const Group &group : groups) {
      if (group.people > 0) {
        ++count;
      }
    }
    return count;
  }

  // Keep calibration, live tracks and the last sequence number across a count reset.
  void reset_counts() {
    in_count = out_count = rejects = 0;
    for (Group &group : groups) {
      group = Group{};
    }
    for (Evidence &item : evidence) {
      item = Evidence{};
    }
  }

  /*
   * Zero means the camera saw no warm spots. We display -1 as "--" when
   * readings are too old, missing, or still changing.
   */
  int thermal_count(uint32_t now) const {
    if (!thermal_fresh(now) || repeats < settings::stable_frames) {
      return -1;
    }
    return blobs;
  }

  /*
   * REQUIRES: count is the current blob count, or -1 for unusable data.
   * EFFECTS: Remember stable positive counts even if the doorway later clears.
   */
  void thermal_frame(int count, uint32_t now) {
    // Start over if the last reading is too old or the count has changed.
    if (!thermal_fresh(now) || count != blobs) {
      repeats = 0;
    }
    thermal_at = now;
    blobs = count;
    if (count < 0) {
      return;
    }
    if (repeats < settings::stable_frames) {
      ++repeats;
    }
    if (repeats == settings::stable_frames && count >= 1 && count <= lidar::max_objects) {
      evidence[count - 1] = {true, now};
    }
  }

  /*
   * REQUIRES: events come from one LiDAR frame, in sequence order.
   * EFFECTS: Check small targets immediately and queue normal crossings.
   */
  void lidar_frame(const lidar::FrameEvents &events, bool valid, uint32_t now) {
    lidar_at = now;
    lidar_valid = valid;
    if (!valid) {
      return;
    }
    for (int i = 0; i < events.count && i < lidar::max_objects; ++i) {
      const lidar::Crossing &event = events.crossings[i];
      if (event.direction == lidar::Direction::None || event.track_id == 0) {
        continue;
      }
      // Skip a crossing we already handled, even if the totals were just reset.
      if (has_sequence && static_cast<int32_t>(event.sequence - last_sequence) <= 0) {
        continue;
      }
      has_sequence = true;
      last_sequence = event.sequence;
      if (event.used_small_patch) {
        check_small(event, now);
      } else {
        add_crossing(event, now);
      }
    }
  }

  /*
   * EFFECTS: Give nearby crossings time to join a group, then check the camera.
   * For example, two tracks need a recent stable count of two warm spots.
   * At the deadline, both sensors still need usable readings, but only trips
   * seen from one end through the middle to the other end can count.
   */
  void update(uint32_t now) {
    const bool lidar_ready = lidar_valid && now - lidar_at <= settings::lidar_fresh_ms;
    const bool thermal_ready = thermal_fresh(now) && blobs <= lidar::max_objects;
    const bool sensors_ready = lidar_ready && thermal_ready;

    for (Group &group : groups) {
      const uint32_t age = now - group.start;
      const bool still_collecting = age < settings::group_ms;
      if (group.people == 0 || still_collecting) {
        continue;
      }

      const bool deadline_reached = age >= settings::window_ms;
      const bool can_count = sensors_ready && !group.conflict;
      if (!deadline_reached) {
        // Keep waiting if the next camera image could confirm the group.
        if (!can_count || !confirmed(group.people, now)) {
          continue;
        }
        in_count += group.in;
        out_count += group.out;
      } else if (can_count) {
        // At the deadline, count only trips seen through the middle.
        in_count += group.full_in;
        out_count += group.full_out;
        if (group.full_in != group.in || group.full_out != group.out) {
          ++rejects;
        }
      } else {
        ++rejects;
      }
      // Free this slot so the next update cannot count these trips again.
      group = Group{};
    }
  }

 private:
  struct Evidence {
    bool seen = false;
    uint32_t time = 0;

    bool fresh(uint32_t now) const {
      return seen && now - time <= settings::thermal_fresh_ms;
    }
  };

  struct Group {
    bool conflict = false; // More distinct track IDs than we can check.
    uint32_t start = 0;
    uint32_t ids[lidar::max_objects] = {};
    int people = 0; // An empty slot has no track IDs.
    int in = 0, out = 0;
    int full_in = 0, full_out = 0; // Only the trips with a full path.

    // A return trip adds a crossing, but the same person needs only one blob.
    void record_id(uint32_t id) {
      for (int i = 0; i < people; ++i) {
        if (ids[i] == id) {
          return;
        }
      }
      if (people == lidar::max_objects) {
        conflict = true;
      } else {
        ids[people++] = id;
      }
    }
  };

  static const int max_groups = 8;
  Group groups[max_groups];
  unsigned long in_count = 0, out_count = 0, rejects = 0;
  uint32_t thermal_at = 0, lidar_at = 0;
  bool lidar_valid = false;
  int blobs = -1, repeats = 0;
  Evidence evidence[lidar::max_objects]; // Index 0 means one blob, index 1 means two.
  bool has_sequence = false;
  uint32_t last_sequence = 0;

  bool thermal_fresh(uint32_t now) const {
    return blobs >= 0 && now - thermal_at <= settings::thermal_fresh_ms;
  }

  /*
   * A two-cell target gets one immediate check. The camera must have seen
   * one stable warm spot since the start of this trip. It may have gone
   * back to zero by the time the object reaches the other side.
   */
  void check_small(const lidar::Crossing &event, uint32_t now) {
    const Evidence &one = evidence[0];
    const bool after_departure = static_cast<int32_t>(one.time - event.departure_time) >= 0;
    const bool heat_ok = thermal_fresh(now) && blobs <= 1 && one.fresh(now) && after_departure;
    if (!event.full_path || !heat_ok) {
      ++rejects;
    } else if (event.direction == lidar::Direction::Enter) {
      ++in_count;
    } else {
      ++out_count;
    }
  }

  /*
   * The camera can see someone just before LiDAR reports a crossing.
   * Check recent stable counts, including those from before the group started.
   */
  bool confirmed(int people, uint32_t now) const {
    if (repeats < settings::stable_frames) {
      return false;
    }
    for (int count = people; count <= lidar::max_objects; ++count) {
      if (evidence[count - 1].fresh(now)) {
        return true;
      }
    }
    return false;
  }

  // Reuse the current group before opening a new one in the first free slot.
  Group *find_group(uint32_t now) {
    Group *free_slot = nullptr;
    for (Group &group : groups) {
      if (group.people == 0) {
        if (!free_slot) {
          free_slot = &group;
        }
      } else if (now - group.start < settings::group_ms) {
        return &group;
      }
    }
    if (free_slot) {
      free_slot->start = now;
    }
    return free_slot;
  }

  void add_crossing(const lidar::Crossing &event, uint32_t now) {
    Group *group = find_group(now);
    if (!group) {
      ++rejects;
      return;
    }
    group->record_id(event.track_id);
    if (event.direction == lidar::Direction::Enter) {
      ++group->in;
      if (event.full_path) {
        ++group->full_in;
      }
    } else {
      ++group->out;
      if (event.full_path) {
        ++group->full_out;
      }
    }
  }
};
} // namespace passage

#endif // TEAM16_EECS300_INTEGRATED_PASSAGECOUNTER_HPP
