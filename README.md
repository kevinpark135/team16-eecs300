# Sensor Code

## Integrated Counter

The integrated sketch reads one 8x8 LiDAR and one MLX90640 thermal camera
on the same ESP32. It reuses the tracker's 16x8 field with only its left half active.
LiDAR produces completed A/B passage events with a track ID and an
increasing event sequence. Thermal supplies supporting counts, not directions.

The integrated sketch uses the same LiDAR tracker and 30 mm lower distance cutoff as
the standalone LiDAR sketch. It shares the thermal-only mode's 20-frame calibration,
27°C minimum, 4°C background difference, eight-pixel minimum, and joined-blob splitting.

| File | Role |
| --- | --- |
| [integrated.ino](integrated/integrated.ino) | Runs one LiDAR plus thermal validation and publishes final counts to the wireless task. |
| [WirelessCommunication.cpp](integrated/WirelessCommunication.cpp) | Connects to the server and exchanges status and reset commands in a separate FreeRTOS task. |
| [server.ino](server/server.ino) | Creates the Wi-Fi AP, displays received counts, and sends reset requests. |
| [sharedVariable.h](integrated/sharedVariable.h) | Keeps Wi-Fi settings, shared message types, parsing, and formatting in one header used by both boards. |
| [passageCounter.hpp](integrated/passageCounter.hpp) | Groups completed passages, validates thermal evidence, and updates IN/OUT/occupancy or rejects unresolved groups. |
| [systemConfig.hpp](integrated/systemConfig.hpp) | Defines polling and reporting intervals and selects passage-validation settings. |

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
Send `g` to the sensor board to toggle its 8x8 grid. Send `r` to clear
final counts, pending decisions, and stored positive thermal evidence while preserving
backgrounds and tracks. Send `R` to reboot the sensor ESP32; both backgrounds are
recalibrated after startup. Occupancy is
initial occupancy plus IN minus OUT and is signed.

Open `integrated/integrated.ino` in Arduino IDE and upload it to the sensor board.
The sketch reads shared headers directly from `lidar/` and
`thermal/MLX90640_Thermal_Camera/`; no source-copy or staging step is needed.
`thermalSources.cpp` includes the thermal implementations for the integrated build.
The sensor board requires the SparkFun VL53L5CX Arduino Library and the ESP32 board
package. PC viewer sources are not part of this firmware.

## Integrated I2C Configuration

The integrated firmware uses **128-byte I2C transfers for both LiDAR and thermal**.
The Wire buffer is explicitly set to 128 bytes before I2C initialization. The LiDAR
packet size is set after successful sensor initialization, and thermal read size is
selected once during setup. Neither sensor switches back to 32-byte transfers.

LiDAR remains at 8x8 / 15 Hz, thermal refresh remains at `0x04`, and the shared I2C
clock remains at 400 kHz. These packet-size settings do not change the sensors'
measurement frequencies or the detection/counting rules. The temporary `p` comparison,
`[perf]` output, and timing measurements have been removed.

The standalone thermal sketch retains its existing 32-byte default in the shared
driver; the integrated sketch explicitly selects 128 bytes. No standalone behavior
is changed by the integrated setting.

## Wireless File Layout

The communication files follow the Lab 07 client/server layout:

```text
integrated/
  integrated.ino             # Existing sensor setup, polling, counters, and commands
  WirelessCommunication.h    # Communication function declarations
  WirelessCommunication.cpp  # Wi-Fi task, sending status, receiving commands
  sharedVariable.h           # Wi-Fi settings and shared message definitions
  passageCounter.hpp         # Existing thermal validation and final counts
  systemConfig.hpp           # Existing sensor and counter settings
  thermalSources.cpp         # Thermal implementation includes
server/
  server.ino                 # Server connection, state, output, and commands
```

`init_wifi_task()` starts communication, `update_shared_status()` passes the current
results to the communication task, and `read_server_command()` returns a received
command to the sensor loop. FreeRTOS queues transfer copies between the tasks.
All server state is kept inside `server.ino`. No separate shared-code directory or
server state header is needed.

## Wireless Server

Upload `server/server.ino` to a second ESP32. This board needs only the ESP32 board
package. Open its Serial Monitor at **115200 baud**. Both sketches share the network
settings at the top of `integrated/sharedVariable.h`:

- Wi-Fi AP: `team16`
- Password: `team16final`
- Server address: `192.168.4.1`, TCP port `80` (newline-delimited data, not HTTP)
- Status transmission and server display: every 500 ms

The server creates the network and the sensor joins it automatically. Powering the
server first is convenient; the client also retries when the server is unavailable.
No external router or Internet connection is needed. Keep `integrated/`, `server/`,
`lidar/`, and `thermal/` together when copying the project. The server includes
`../integrated/sharedVariable.h` so both boards use the same settings and message format.

The server starts in counts-only mode. Each update is one line, with a blank line
between updates:

```text
IN: 12    OUT: 8    OCCUPANCY: 4

IN: 12    OUT: 8    OCCUPANCY: 4
```

| Serial input on the server | Result |
| --- | --- |
| `d` | Show only the integrated calibration/status line, with a blank line between updates. |
| `D` | Return to IN, OUT, and occupancy on one line. |
| `r` | Request a count reset on the sensor; keep background calibration and tracks. |
| `R` | Request a hard reset of the sensor ESP32 with `ESP.restart()`. The server stays running. |

Serial Monitor may append a newline; it is ignored. The sensor's local `r` and `R`
commands have the same reset behavior. Its local `g` command controls only its local
grid display. Server debug mode reproduces the integrated default status line,
including IN, OUT, CENTROID, OCCUPANCY, THERMAL, PENDING, REJECTED, and thermal errors.

The sensor remains the source of the final counts. The server replaces its displayed
values with each newer snapshot; it does not add incoming totals. If no newer snapshot
arrives for 2500 ms, counts display `--`. Reconnecting restores the latest totals.
The network task exchanges copies through FreeRTOS queues and never reads sensor or
counter objects directly, so reconnect waits do not run in the sensor loop.

Reset requests are acknowledged in telemetry and retried with the same command ID.
The sensor rejects duplicates, expired commands, and commands for an earlier boot.
Requests are accepted only while the sensor is connected with fresh telemetry and
expire after at most five seconds. The server waits for an updated snapshot rather
than clearing only its own display. `R` restarts the sensor after a short acknowledgement
window; it clears RAM counts and restarts both calibrations. Counts are not saved to flash.

Firmware compilation and host simulations do not establish physical Wi-Fi range,
reconnection performance, or sensor accuracy. Check those with both boards powered.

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

## Build and Verification

Use Arduino IDE with the ESP32 board package installed. Select each board's port before
uploading `integrated/integrated.ino` or `server/server.ino`. The sensor board also needs
the SparkFun VL53L5CX Arduino Library. The server has no external library dependency.
The standalone single-LiDAR sketch remains `lidar/lidar.ino`.

Verification covers ESP32 firmware compilation and host simulations of packets,
client/server communication, output modes, reset commands, and the sensor-to-server
count pipeline. The host-only tests and their simulated Arduino/FreeRTOS support
files are kept outside the product repository. Physical board testing is still
needed to verify wireless behavior and sensor accuracy.
