#ifndef TEAM16_EECS300_INTEGRATED_SRC_THERMAL_BLOBDETECTOR_HPP
#define TEAM16_EECS300_INTEGRATED_SRC_THERMAL_BLOBDETECTOR_HPP

#include "../regions.hpp"
#include <algorithm>
#include <cmath>
#include <stdint.h>
#include <vector>

namespace thermal {
using namespace std;

const int width = 32;
const int height = 24;
const int pixel_count = width * height;
const int calibration_frames = 20;
const float min_temp_c = 24.0f;
const float min_rise_c = 2.0f;
const int min_area = 8;
const uint32_t stale_ms = 2000;

// The order is part of the wireless status message.
enum class Status { Waiting, Calibrating, Ready, Degraded, Invalid, Stale };

/*
 * A blob is a patch of warm pixels that touch along an edge or a corner.
 * Count them in this image. LiDAR handles movement between images.
 */
class BlobDetector {
 public:
  Status status() const { return state; }

  /*
   * REQUIRES: One complete 32x24 frame in degrees Celsius, in row order.
   * MODIFIES: Learns a fixed background during the first 20 frames.
   * EFFECTS: Returns this frame's blob count, or -1 if it cannot verify a passage.
   */
  int process_frame(const float temp[]) {
    if (frames < calibration_frames) {
      calibrate(temp);
      return -1;
    }

    /*
     * A pixel must be warm enough on its own and warmer than the same
     * spot in the empty doorway. This filters out objects that stay warm.
     */
    bool warm[pixel_count];
    int valid = 0;
    for (int i = 0; i < pixel_count; ++i) {
      if (!isfinite(temp[i]) || !isfinite(background[i])) { continue; }
      ++valid;
      const double rise = static_cast<double>(temp[i]) - background[i];
      warm[i] = temp[i] >= min_temp_c && rise >= min_rise_c;
    }
    if (valid < pixel_count) {
      // Even one missing pixel could break a patch into two pieces.
      state = valid == 0 ? Status::Invalid : Status::Degraded;
      return -1;
    }

    state = Status::Ready;
    return count_blobs(warm, temp);
  }

 private:
  Status state = Status::Waiting;
  int frames = 0;
  vector<float> samples[calibration_frames];
  float background[pixel_count] = {};

  // Store one frame at a time so calibration only needs 20 temporary buffers.
  void calibrate(const float temp[]) {
    samples[frames].assign(temp, temp + pixel_count);
    state = Status::Invalid;
    for (float value : samples[frames]) {
      if (isfinite(value)) {
        state = Status::Calibrating;
        break;
      }
    }
    ++frames;
    if (frames < calibration_frames) { return; }

    for (int i = 0; i < pixel_count; ++i) {
      background[i] = median_temperature(i);
    }
    // Once the background is ready, release the startup images to save RAM.
    for (vector<float> &frame : samples) {
      frame.clear();
      frame.shrink_to_fit();
    }
  }

  // EFFECTS: Ignore bad readings. At least half the frames must be usable.
  float median_temperature(int pixel) const {
    float values[calibration_frames];
    int count = 0;
    for (const vector<float> &frame : samples) {
      if (isfinite(frame[pixel])) {
        values[count++] = frame[pixel];
      }
    }
    if (count * 2 < calibration_frames) { return NAN; }
    /*
     * Use the middle reading so a single hot frame has little effect.
     * For an even number of readings, average the two in the middle.
     */
    sort(values, values + count);
    const double low = values[(count - 1) / 2];
    const double high = values[count / 2];
    return static_cast<float>((low + high) / 2.0);
  }

  // MODIFIES: collect_region clears each connected patch in warm.
  int count_blobs(bool warm[], const float temp[]) const {
    int blobs = 0;
    int pixels[pixel_count];
    for (int i = 0; i < pixel_count; ++i) {
      if (!warm[i]) { continue; }
      const int size = collect_region(warm, width, height, i, pixels);
      if (size < min_area) { continue; }
      ++blobs;
      // A large patch can count as two if a cool strip separates two warm areas.
      if (size < 2 * min_area) { continue; }
      if (can_split(pixels, size, temp, true) || can_split(pixels, size, temp, false)) {
        ++blobs;
      }
    }
    return blobs;
  }

  // Find the warmest row or column on one side of a possible split.
  int peak(const int counts[], const double rise[], int first, int stop, int step) const {
    int best = -1;
    for (int i = first; i != stop; i += step) {
      if (counts[i] >= 2 && (best < 0 || rise[i] > rise[best])) { best = i; }
    }
    return best;
  }

  /*
   * Two people can touch in the image. Look for a cooler strip between two peaks.
   * REQUIRES: pixels lists one connected region containing at least 2 * min_area cells.
   */
  bool can_split(const int pixels[], int size, const float temp[], bool columns) const {
    const int length = columns ? width : height;
    const int min_separation = 4;
    const double min_depth_c = 2.0;
    // For each column (or row), find the average rise above the background.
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

    /*
     * Try each strip as the gap. Each side needs enough pixels to count
     * on its own, even after leaving out the pixels in the gap.
     */
    int before = 0;
    for (int gap = 1; gap + 1 < length; ++gap) {
      before += area[gap - 1];
      const int after = size - before - area[gap];
      if (area[gap] == 0 || before < min_area || after < min_area) { continue; }
      const int left = peak(area, rise, 0, gap, 1);
      const int right = peak(area, rise, length - 1, gap, -1);
      if (left < 0 || right < 0 || right - left < min_separation) { continue; }
      const double depth = min(rise[left], rise[right]) - rise[gap];
      if (depth >= min_depth_c) { return true; }
    }
    return false;
  }
};
} // namespace thermal

#endif // TEAM16_EECS300_INTEGRATED_SRC_THERMAL_BLOBDETECTOR_HPP
