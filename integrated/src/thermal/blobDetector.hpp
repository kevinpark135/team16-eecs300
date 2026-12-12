#pragma once

#include "../regions.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace thermal {
const int width = 32;
const int height = 24;
const int pixel_count = width * height;
const int calibration_frames = 20;
const float min_temp_c = 24.0f;
const float min_rise_c = 2.0f;
const int min_area = 8;
const std::uint32_t stale_ms = 2000;

// The order is part of the wireless status message.
enum class Status { Waiting, Calibrating, Ready, Degraded, Invalid, Stale };

class BlobDetector {
 public:
  Status status() const { return state; }

  // REQUIRES: One complete 32x24 frame in degrees Celsius, in row order.
  // MODIFIES: Learns a fixed background during the first 20 frames.
  // EFFECTS: Returns this frame's blob count, or -1 if it cannot verify a passage.
  int process_frame(const float temp[]) {
    if (frames < calibration_frames) {
      calibrate(temp);
      return -1;
    }

    bool warm[pixel_count] = {};
    int valid = 0;
    for (int i = 0; i < pixel_count; ++i) {
      if (!std::isfinite(temp[i]) || !std::isfinite(background[i])) { continue; }
      ++valid;
      const double rise = static_cast<double>(temp[i]) - background[i];
      warm[i] = temp[i] >= min_temp_c && rise >= min_rise_c;
    }
    if (valid < pixel_count) {
      state = valid == 0 ? Status::Invalid : Status::Degraded;
      return -1;
    }

    state = Status::Ready;
    int blobs = 0;
    int pixels[pixel_count];
    for (int i = 0; i < pixel_count; ++i) {
      if (!warm[i]) { continue; }
      const int size = collect_region(warm, width, height, i, pixels);
      if (size < min_area) { continue; }
      ++blobs;
      if (size >= 2 * min_area && (can_split(pixels, size, temp, true) ||
                                  can_split(pixels, size, temp, false))) {
        ++blobs;
      }
    }
    return blobs;
  }

 private:
  Status state = Status::Waiting;
  int frames = 0;
  std::vector<float> samples[pixel_count];
  float background[pixel_count] = {};

  // Take each pixel's median to limit the effect of isolated hot readings.
  void calibrate(const float temp[]) {
    state = Status::Invalid;
    for (int i = 0; i < pixel_count; ++i) {
      if (frames == 0) { samples[i].reserve(calibration_frames); }
      if (std::isfinite(temp[i])) {
        samples[i].push_back(temp[i]);
        state = Status::Calibrating;
      }
    }
    if (++frames < calibration_frames) { return; }
    for (int i = 0; i < pixel_count; ++i) {
      std::vector<float> &values = samples[i];
      const int n = values.size();
      background[i] = NAN;
      if (n >= (calibration_frames + 1) / 2) {
        std::sort(values.begin(), values.end());
        const double low = values[(n - 1) / 2];
        const double high = values[n / 2];
        background[i] = static_cast<float>((low + high) / 2.0);
      }
      values.clear();
      values.shrink_to_fit();
    }
  }

  // Find the warmest row or column on one side of a possible split.
  int peak(const int counts[], const double rise[], int first, int stop, int step) const {
    int best = -1;
    for (int i = first; i != stop; i += step) {
      if (counts[i] >= 2 && (best < 0 || rise[i] > rise[best])) { best = i; }
    }
    return best;
  }

  // Two people can touch in the image. Look for a cooler strip between two peaks.
  // REQUIRES: pixels lists one connected region containing at least 2 * min_area cells.
  bool can_split(const int pixels[], int size, const float temp[], bool columns) const {
    const int length = columns ? width : height;
    const int min_separation = 4;
    const double min_depth_c = 2.0;
    int area[width] = {};
    double rise[width] = {};
    for (int i = 0; i < size; ++i) {
      const int pixel = pixels[i];
      const int pos = columns ? pixel % width : pixel / width;
      ++area[pos];
      rise[pos] += static_cast<double>(temp[pixel]) - background[pixel];
    }
    for (int i = 0; i < length; ++i) {
      if (area[i] > 0) { rise[i] /= area[i]; }
    }

    int before = 0;
    for (int gap = 1; gap + 1 < length; ++gap) {
      before += area[gap - 1];
      const int after = size - before - area[gap];
      if (area[gap] == 0 || before < min_area || after < min_area) { continue; }
      const int left = peak(area, rise, 0, gap, 1);
      const int right = peak(area, rise, length - 1, gap, -1);
      if (left < 0 || right < 0 || right - left < min_separation) { continue; }
      const double depth = std::min(rise[left], rise[right]) - rise[gap];
      if (depth >= min_depth_c) { return true; }
    }
    return false;
  }
};
} // namespace thermal
