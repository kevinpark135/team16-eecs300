#pragma once

#include "src/lidar/counterTypes.hpp"
#include "systemConfig.hpp"

namespace passage {
// LiDAR supplies direction. Thermal counts can confirm a crossing, never create one.
class PassageCounter {
 public:
  unsigned long entries() const { return in_count; }
  unsigned long exits() const { return out_count; }
  unsigned long rejected() const { return rejects; }
  long occupancy() const {
    return settings::initial_occupancy + static_cast<long>(in_count) - static_cast<long>(out_count);
  }
  int pending() const {
    int count = 0;
    for (const Group &group : groups) {
      if (group.active) { ++count; }
    }
    return count;
  }

  // Keep calibration, live tracks and the last sequence number across a count reset.
  void reset_counts() {
    in_count = out_count = rejects = 0;
    for (Group &group : groups) { group = Group{}; }
    for (Evidence &item : evidence) { item = Evidence{}; }
  }

  int thermal_count(std::uint32_t now) const {
    if (!thermal_fresh(now) || repeats < settings::stable_frames) { return -1; }
    return blobs;
  }

  // REQUIRES: count is the current blob count, or -1 for unusable data.
  // EFFECTS: Remember stable positive counts even if the doorway later clears.
  void thermal_frame(int count, std::uint32_t now) {
    if (!thermal_fresh(now) || count != blobs) { repeats = 0; }
    thermal_at = now;
    blobs = count;
    if (count < 0) { return; }
    if (repeats < settings::stable_frames) { ++repeats; }
    if (thermal_count(now) >= 1 && count <= lidar::max_objects) {
      evidence[count - 1] = {true, now};
    }
  }

  // REQUIRES: events come from one LiDAR frame, in sequence order.
  // EFFECTS: Check small targets immediately and queue normal crossings.
  void lidar_frame(const lidar::FrameEvents &events, bool valid, std::uint32_t now) {
    lidar_at = now;
    lidar_valid = valid;
    if (!valid) { return; }
    for (int i = 0; i < events.count && i < lidar::max_objects; ++i) {
      const lidar::Crossing &event = events.crossings[i];
      if (event.direction == lidar::Direction::None || event.track_id == 0) { continue; }
      if (has_sequence && static_cast<std::int32_t>(event.sequence - last_sequence) <= 0) {
        continue;
      }
      has_sequence = true;
      last_sequence = event.sequence;
      if (event.needs_heat) { check_small(event, now); }
      else { add_crossing(event, now); }
    }
  }

  // Resolve groups as soon as heat confirms them, or at the two-second deadline.
  void update(std::uint32_t now) {
    for (Group &group : groups) {
      if (!group.active) { continue; }
      const std::uint32_t age = now - group.start;
      if (age < settings::group_ms) { continue; }

      const bool valid = !group.conflict && lidar_valid && now - lidar_at <= settings::lidar_fresh_ms &&
                         thermal_fresh(now) && blobs <= lidar::max_objects;
      if (age >= settings::window_ms) {
        if (valid) {
          in_count += group.full_in;
          out_count += group.full_out;
        }
        if (!valid || group.full_in != group.in || group.full_out != group.out) { ++rejects; }
      } else if (valid && thermal_count(now) >= 0 && confirmed(group, now)) {
        in_count += group.in;
        out_count += group.out;
      } else {
        continue;
      }
      group = Group{};
    }
  }

 private:
  struct Evidence {
    bool seen = false;
    std::uint32_t time = 0;
  };

  struct Group {
    bool active = false;
    bool conflict = false;
    std::uint32_t start = 0;
    std::uint32_t ids[lidar::max_objects] = {};
    int people = 0;
    int in = 0, out = 0;
    int full_in = 0, full_out = 0;

    // A return trip adds a crossing, but the same person needs only one blob.
    void record_id(std::uint32_t id) {
      for (int i = 0; i < people; ++i) {
        if (ids[i] == id) { return; }
      }
      if (people == lidar::max_objects) { conflict = true; }
      else { ids[people++] = id; }
    }
  };

  static const int max_groups = 8;
  Group groups[max_groups];
  unsigned long in_count = 0, out_count = 0, rejects = 0;
  std::uint32_t thermal_at = 0, lidar_at = 0;
  bool lidar_valid = false;
  int blobs = -1, repeats = 0;
  Evidence evidence[lidar::max_objects]; // Index 0 means one blob, index 1 means two.
  bool has_sequence = false;
  std::uint32_t last_sequence = 0;

  bool thermal_fresh(std::uint32_t now) const {
    return blobs >= 0 && now - thermal_at <= settings::thermal_fresh_ms;
  }

  // A two-cell target needs one stable blob observed after its departure.
  void check_small(const lidar::Crossing &event, std::uint32_t now) {
    const Evidence &one = evidence[0];
    const bool recent = one.seen && now - one.time <= settings::thermal_fresh_ms &&
                        static_cast<std::int32_t>(one.time - event.departure_at) >= 0;
    if (!event.full_path || !recent || !thermal_fresh(now) || blobs > 1) { ++rejects; }
    else if (event.direction == lidar::Direction::Enter) { ++in_count; }
    else { ++out_count; }
  }

  bool confirmed(const Group &group, std::uint32_t now) const {
    for (int count = group.people; count <= lidar::max_objects; ++count) {
      const Evidence &item = evidence[count - 1];
      if (!item.seen || now - item.time > settings::thermal_fresh_ms) { continue; }
      const auto offset = static_cast<std::int32_t>(item.time - group.start);
      if (offset >= -static_cast<std::int32_t>(settings::thermal_fresh_ms) &&
          offset < static_cast<std::int32_t>(settings::window_ms)) { return true; }
    }
    return false;
  }

  // Reuse the current group before opening a new one in the first free slot.
  Group *find_group(std::uint32_t now) {
    Group *free_slot = nullptr;
    for (Group &group : groups) {
      if (group.active && now - group.start < settings::group_ms) { return &group; }
      if (!group.active && !free_slot) { free_slot = &group; }
    }
    if (free_slot) {
      free_slot->active = true;
      free_slot->start = now;
    }
    return free_slot;
  }

  void add_crossing(const lidar::Crossing &event, std::uint32_t now) {
    Group *group = find_group(now);
    if (!group) {
      ++rejects;
      return;
    }
    group->record_id(event.track_id);
    if (event.direction == lidar::Direction::Enter) {
      ++group->in;
      if (event.full_path) { ++group->full_in; }
    } else {
      ++group->out;
      if (event.full_path) { ++group->full_out; }
    }
  }
};
} // namespace passage
