# Sensor Code

## Integrated Counter

The integrated sketch runs the latest 16x8 LiDAR tracker and the thermal blob detector
on the same ESP32. LiDAR produces completed A/B passage events with a track ID and an
increasing event sequence. Thermal supplies supporting counts, not directions.

The integrated sketch uses the same LiDAR tracker and 30 mm lower distance cutoff as
the standalone LiDAR sketch. It shares the thermal-only mode's 20-frame calibration,
27°C minimum, 4°C background difference, eight-pixel minimum, and joined-blob splitting.

| File | Role |
| --- | --- |
| [integrated.ino](integrated/integrated.ino) | Runs the dual-LiDAR and thermal counter. |
| [integrated_single.ino](integrated_single/integrated_single.ino) | Reads one LiDAR on LPn GPIO26 and validates its passage events with thermal frames. |
| [passageCounter.hpp](integrated/passageCounter.hpp) | Groups completed passages, validates thermal evidence, and updates IN/OUT/occupancy or rejects unresolved groups. |
| [systemConfig.hpp](integrated/systemConfig.hpp) | Defines polling and reporting intervals and selects passage-validation settings. |
| [passageCounter_test.cpp](misc/tests/passageCounter_test.cpp) | Exercises thermal stability, mismatches, timeouts, resets, replay protection, and the actual LiDAR-to-fusion pipeline using synthetic data. |

Completed LiDAR events arriving within 200 ms are collected as one group. After that
collection interval, a group can be accepted if both sensor inputs are fresh and there
is recent stable thermal evidence for at least as many distinct track IDs as the group
contains. Thermal counts must match on two consecutive valid complete frames. Current
invalid/degraded thermal data cannot approve a group. Recent positive evidence remains
usable when a valid stable empty image follows the passage.

| Evidence | Final result |
| --- | --- |
| Thermal 1, one completed LiDAR passage | Count its direction once. |
| Thermal 2, one completed LiDAR passage | Count once; do not invent a second passage. |
| Thermal 2, two distinct completed passages | Count both actual directions, including one IN plus one OUT. |
| Thermal 1, two distinct completed passages in the same group | Hold for possible stable thermal 2; reject if unresolved. |
| No valid positive evidence, stale input, unsupported thermal count above 2, or an over-capacity group | Hold, then reject if unresolved. |

A held group expires 2000 ms after its first event. Thermal evidence must be at most
1500 ms old, and the last valid LiDAR observation at most 500 ms old. A maximum of eight
groups is queued. Replayed LiDAR sequence numbers are ignored; a genuine full return by
the same track has a new sequence and can count in the opposite direction. There is no
scene-wide WAIT_CLEAR state: people remaining in view cannot by themselves lock out new
completed passages. Rejected counts refer to groups, or individual events refused when
the queue is full, rather than an inferred number of people.

This validation uses temporal count agreement, not spatial thermal/LiDAR identity matching.
Close independent passages within 200 ms can be grouped together; adjust `groupMs` in
`CounterConfig` after physical testing. Stable thermal counts can merge or split people,
so strict validation can reject otherwise correct LiDAR passages. The LiDAR detector's
existing overlap and connected-region limitations still apply.

The default serial output is a summary of final IN, OUT, CENTROID, OCCUPANCY, THERMAL,
PENDING, and REJECTED. `--` means unavailable/stale (or an unstable thermal count), not zero.
`SHOW_FOV = true` in `integrated.ino` enables the dual distance grid. In the single build,
send `g` to toggle its 8x8 grid. Send `r` to clear
final counts, pending decisions, and stored positive thermal evidence while preserving
backgrounds and tracks. Send `R` to restart both background calibrations. Occupancy is
initial occupancy plus IN minus OUT and is signed.

Open `integrated/integrated.ino` directly in Arduino IDE, or build with
`make firmware-integrated`. For the backup, connect one LiDAR to the left connector
(`LPn` on GPIO26) and connect the thermal camera. Open
`integrated_single/integrated_single.ino` or build with `make firmware-integrated-single`.
The backup runs the same passage validation using the active 8x8 view on the left
side of the 16x8 field. PC viewer sources remain under `thermal/` and are excluded
from the ESP32 sketch. Shared files in `integrated/` are synchronized copies: edit the
canonical LiDAR headers under `lidar/` and thermal sources under
`thermal/`, then run `make sync-integrated` before direct Arduino IDE compilation.
The firmware Makefile target synchronizes automatically, and `make test-integrated`
checks that copies match.

## Single LiDAR

| File | Role |
| --- | --- |
| [lidar.ino](lidar/lidar.ino) | Reads one LiDAR on LPn GPIO26, displays its 8x8 grid, and runs the passage tracker and serial controls. |
| [combinedField.hpp](lidar/combinedField.hpp) | Maps the single sensor frame into the shared detector with `submitSingle()`. |
| [directionSettings.hpp](lidar/directionSettings.hpp) | Defines field dimensions and detection thresholds. |
| [counterTypes.hpp](lidar/counterTypes.hpp) | Defines observations, events, endpoint confirmation, and per-track passage state. |
| [directionCounter.hpp](lidar/directionCounter.hpp) | Learns backgrounds, extracts regions, tracks objects, and emits completed passage events. |
| [lidarDiagnostics.hpp](lidar/lidarDiagnostics.hpp) | Prints detection and track details. |
| [lidarCommon.hpp](lidar/lidarCommon.hpp) | Defines hardware settings, sensor initialization, and reading validation. |

Open `lidar/lidar.ino` in Arduino IDE. The sketch folder and primary sketch file
are both named `lidar`. All six required headers are in the same folder, so the
active sketch does not depend on `legacy/`.

## Legacy Dual LiDAR

Older dual-LiDAR and direction-sensing sketches are preserved locally under
`lidar/legacy/`. This directory is excluded from Git. The following notes describe
the archived dual-LiDAR implementation.

The dual-LiDAR sketch uses the displayed field's vertical axis: downward movement is IN,
upward movement is OUT, preserving the previous mounting convention. These labels must
be checked against the physical entry/exit direction. A count now requires an observed
transition between the two endpoint zones on the same track. Both sketches use
A (`y <= 2`), B (`y >= 5`), and one valid observation per endpoint. The wider zones
and single-frame confirmation allow shorter observations near either end of the field.
The scene must be empty for 15 paired startup
frames. Each detection update needs a new frame from both sensors, with host receive
times no more than 100 ms apart; this does not synchronize the sensors' exposures.
Send lowercase `r` in Serial Monitor to reset IN, OUT, and occupancy to zero while
preserving background calibration and current tracks. Uppercase `R` clears all state
and restarts calibration. The grid displays the latest readings
independently, with `X` for invalid cells (including readings below 30 mm) and `--`
for frames older than 500 ms. The same lower distance cutoff applies to background
learning and detection.

The detector groups foreground cells using eight-neighbor connectivity across the entire
field, including the sensor seam. Each region needs at least three cells. Its centroid
uses inverse-distance weights; its bounds and mean distance are also recorded. All qualifying
raw regions are kept until duplicate merging finishes, before selecting at most two tracking inputs.
No head shape, person-height filter, or 3D coordinate conversion is used.

Central duplicate merging uses regions that belong exclusively to opposite sensor halves.
Their centroids must be within the central band, close along the travel axis, and similar
in mean measured distance for two consecutive paired frames. Mutual best matches are required;
equal-cost alternatives stay separate. Confirmed pair history takes priority when choosing partners.
A confirmed pair uses wider hold thresholds, so small range or centroid changes do not restart
confirmation. Three consecutive observations outside the hold thresholds release the pair;
two consecutive, consistently opposing motion steps also release it. During the release grace,
the pair stays one centroid, but uncertain observations supply neither departure nor arrival evidence.
Up to two missing pair observations retain the merge history. Actual detections still come only
from the current frame: a missing object displays zero centroids and cannot generate a crossing.
A single connected region spanning the seam can continue the existing pair history.

Observation age alone no longer permanently blocks merging. Two consecutive observations outside
the hold thresholds, or consistently opposing motion, mark a pair as previously separate. Such
pairs keep their independent passage decisions and need four consecutive entry-compatible frames
before merging. Other pending entry pairs cannot emit crossing events. A confirmed pair becomes
one cell-count-weighted centroid, preserving the older track ID and its passage state when possible.
This is a heuristic: two nearby people with similar distances and motion can still be confused.
Thermal remains a validator of completed passages in `integrated/`; it does not decide these merges.

The tuning settings are in `MultiObjectConfig` in `directionSettings.hpp`:

| Setting | Initial value | Meaning |
| --- | --- | --- |
| `mergeEnabled` | `true` | Enable central duplicate merging; disable for comparison. |
| `mergeCenterHalfWidthCells` | `4.0` | Candidate x range is 3.5 through 11.5 around the center at 7.5. |
| `mergeMaxYDifferenceCells` | `1.0` | Maximum difference between the two region centroids along y. |
| `mergeMaxDistanceDifferenceMm` | `150` | Maximum difference in region mean distances, in mm. |
| `mergeConfirmFrames` | `2` | Consecutive compatible paired observations needed to merge. |
| `mergeKeepCenterHalfWidthCells` | `5.0` | Wider hold band, from x=2.5 through 12.5, for an already confirmed pair. |
| `mergeKeepMaxYDifferenceCells` | `1.5` | Maximum y difference for holding an already confirmed pair. |
| `mergeKeepMaxDistanceDifferenceMm` | `225` | Maximum mean-distance difference for holding an already confirmed pair. |
| `mergeReleaseFrames` | `3` | Consecutive observations outside hold limits, or unmatched pair observations, before release. |
| `mergeSeparationConfirmFrames` | `2` | Consecutive separation observations needed for stronger rechecking; consistently opposing steps release a confirmed pair. |
| `mergeReevaluateFrames` | `4` | Consecutive entry-compatible observations needed to merge a previously separated pair. |
| `zoneAEnd` / `zoneBStart` | `2.0` / `5.0` | Departure/arrival zones along the configured, direction-corrected motion axis. |
| `zoneConfirmFrames` | `1` | Consecutive observations needed at both departure and arrival. |

For each track, A to B adds one IN and B to A adds one OUT. Returning to the departure
side from the middle adds nothing. Remaining on the arrival side cannot count again;
that side becomes the departure side for a later full return. An object first seen in
the middle must establish an endpoint before it can complete a passage. Direct observed
A-to-B jumps are allowed when association succeeds, so an intermediate frame is not mandatory.
The old minimum-speed and direction-streak rules no longer determine dual-LiDAR counts.
The old one-centroid implementation is retained only under `misc/legacy/` for regression
checks. Both running sketches use the same fixed 16x8 A/B tracker.

The computation flow is background/regions -> duplicate merging -> track association ->
per-track passage state -> events. A pair's history stores an observed departure while
the merge is pending. Tracks use the same endpoint confirmation rules and decide crossings.
Duplicate partners are ranked by
explicit priority: existing confirmed relation, entry-compatible pair, hold-compatible
pair, then other pairs. Equal-priority/equal-cost alternatives remain separate. Direction
is written to each event when it is emitted; tracks do not retain a second last-direction
state. Frame event IDs and sequence numbers remain available for thermal validation.

Tracking still tests all two-object assignments using predicted 2D positions and a five-cell
association radius around either the prediction or last sighting. Five unmatched paired frames,
or more than 500 ms without an observation, retire a track without clearing other tracks or totals.
Brief losses retain its established endpoint, but never supply an inferred arrival. Pending merge
confirmation can retain actually observed departure evidence for a newly consolidated track.
Lost tracks reserve their slots until retirement.

The serial report includes one spaced summary line:
`RUNNING COUNT | IN: #              OUT: #              CENTROID: #              OCCUPANCY: #`.
`OCCUPANCY` is the signed difference IN minus OUT since the last reset; it can be
negative if exits exceed entries, since no initial room population is configured.
The standalone sketch starts with the grid and counts visible. Send `g` to toggle
the grid and `d` to enable or disable optional detection and track diagnostics.
`CENTROID` is the number of detections after confirmed duplicate merging (up to two),
not the number of retained tracks. It shows `--` when that frame is older than 500 ms.
Before a pair is confirmed it can still
show two centroids. If more than two regions remain after merging, the detector displays
the largest two and pauses tracking/counting for that frame.

This version targets spatially separated objects. Touching people in one connected region
are still one detection; retaining duplicate history does not split that region into people.
Integrated thermal validation does not create additional centroids or directions. Region count is
not guaranteed to equal people count. Synthetic tests do not establish physical two-person or wheelchair accuracy.

Standalone diagnostics report detection bounds, centroids, distances, and active track
IDs with departure zone (`anchor`), current candidate zone, missed frames, and merge
trust flags. Track coordinates with `observed=0` are retained history. Reports run at most
every 500 ms. Send `g` to hide the grid when collecting diagnostic logs.
`COUNTER_SETTINGS` in the standalone sketch selects its profile and is reused by full reset.

`FIELD_MASK` in `2LiDARs_direction.ino` optionally excludes confirmed door-frame cells.
It defaults to all zeros (no exclusions). Each sensor has eight row bytes in rotated
display coordinates; bit 0 is local column 0, bit 7 is local column 7. For example,
`0b00000001` in L row 3 excludes global `(x=0,y=3)`; the same value in R row 3 excludes
`(x=8,y=3)`. Excluded cells show `M` and do not enter background learning, segmentation,
or tracking. `R` preserves the configured mask while recalibrating. Change the mask only
after identifying the stationary false region; masking a passage cell can hide a person.
Moving the sensors to 35 cm does not automatically select a mask or retune merging/zones.
After changing the mounting or mask, rebuild/upload and calibrate with the view empty.

## Thermal Firmware

| File | Role |
| --- | --- |
| [MLX90640_Thermal_Camera.ino](thermal/MLX90640_Thermal_Camera/MLX90640_Thermal_Camera.ino) | Reads complete MLX90640 frames and prints the current blob count by default. |
| [MLX90640_API.h](thermal/MLX90640_Thermal_Camera/MLX90640_API.h) | Declares sensor functions and calibration structures. |
| [MLX90640_API.cpp](thermal/MLX90640_Thermal_Camera/MLX90640_API.cpp) | Reads sensor frames and calculates calibrated temperatures. |
| [MLX90640_I2C_Driver.h](thermal/MLX90640_Thermal_Camera/MLX90640_I2C_Driver.h) | Declares the thermal sensor's I2C interface. |
| [MLX90640_I2C_Driver.cpp](thermal/MLX90640_Thermal_Camera/MLX90640_I2C_Driver.cpp) | Implements I2C register reads and writes. |
| [thermalCamera.hpp](thermal/MLX90640_Thermal_Camera/thermalCamera.hpp) | Declares the thermal adapter used by the integrated counter. |
| [thermalCamera.cpp](thermal/MLX90640_Thermal_Camera/thermalCamera.cpp) | Initializes thermal sensing and combines subpages into complete frames. |
| [Thermal_Config.h](thermal/MLX90640_Thermal_Camera/Thermal_Config.h) | Selects blob counts, binary frames, or diagnostic text. |

Upload the thermal sketch directly from Arduino IDE and open Serial Monitor at 115200 baud.
Keep the scene empty for the first 20 complete frames while the detector learns the background.
The standalone count mode requires eight or more connected pixels, each at least 27°C and
at least 4°C warmer than its calibrated background.
For a joined region, it checks the average temperature rise in each row and column. It
can split the region once if two peaks are at least four pixels apart, the intervening
row or column is at least 2°C below both peaks, and each side has at least eight pixels.
The monitor prints `BLOBS: n` for the current frame or `BLOBS: --` while a count is unavailable.

## Detection and Viewer

| File | Role |
| --- | --- |
| [blobDetector.hpp](thermal/MLX90640_Thermal_Camera/blobDetector.hpp) | Learns a temperature background and detects connected warm regions. |
| [thermaltest.cpp](thermal/thermaltest.cpp) | Displays serial temperature frames and blob overlays with SDL. |
| [packetReader.hpp](thermal/packetReader.hpp) | Reconstructs temperature packets from serial bytes. |
| [floatPacket.hpp](thermal/floatPacket.hpp) | Defines the temperature packet and payload size. |

## Build

| File | Role |
| --- | --- |
| [Makefile](Makefile) | Builds the viewer and ESP32 firmware and removes generated files. |
| [thermal/Makefile](thermal/Makefile) | Builds the SDL thermal viewer. |

## Important CLIs

Run these commands from the repository root:

### Thermal Viewer: Compile and Run

```sh
make viewer                     # Compile thermaltest (same as make)
ls /dev/cu.*                    # Find the serial device on macOS
./build/thermaltest /dev/cu.usbserial-0001
```

Replace `/dev/cu.usbserial-0001` with the device listed for your board.
To compile and launch in one command:

```sh
make viewer && ./build/thermaltest /dev/cu.usbserial-0001
```

The viewer needs the thermal binary firmware (`make firmware-thermal-binary`),
uploaded to the board. For an Arduino IDE upload, set `THERMAL_BLOB_COUNT_MODE` to `0`
in `Thermal_Config.h` and leave `THERMAL_DIAGNOSTIC_MODE` at `0`. Close Serial Monitor before opening the viewer
so only one program uses the serial port.

### Main Makefile Commands

```sh
make                            # Build the SDL viewer
make viewer                     # Explicitly build the SDL viewer
make firmware                   # Build all firmware variants
make firmware-lidar             # Build dual LiDAR firmware
make firmware-single-lidar      # Build single LiDAR firmware
make firmware-integrated        # Build the integrated counter
make firmware-integrated-single # Build the one-LiDAR and thermal backup
make firmware-thermal           # Build all three thermal output modes
make firmware-thermal-count     # Build thermal-only blob counts for Serial Monitor
make firmware-thermal-binary    # Build thermal firmware for the SDL viewer
make firmware-thermal-diagnostic # Build human-readable thermal diagnostics
make stage-integrated           # Collect integrated sketch files without compiling
make test-lidar                 # Run single- and multi-object synthetic LiDAR checks
make sync-integrated            # Refresh shared files for direct Arduino IDE upload
make test-integrated            # Check source copies and run synthetic fusion checks
make clean                      # Remove the build directory
```

The viewer is saved as `build/thermaltest`; firmware output is saved under `build/firmware/`. Firmware targets compile without uploading to the board.

The viewer requires a C++17 compiler and SDL2 with `sdl2-config`. Firmware builds require Arduino CLI, the ESP32 board package, and the SparkFun VL53L5CX library.

The default board is `esp32:esp32:esp32`. Override `FQBN`, `ARDUINO_CLI`, `ARDUINO_DATA`, or `LIDAR_LIBRARY` when needed:

```sh
make firmware-lidar FQBN=esp32:esp32:esp32
make firmware-lidar ARDUINO_CLI="/path/to/arduino-cli"
```
