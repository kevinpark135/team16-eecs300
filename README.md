# Sensor Code

## Integrated Counter

The integrated sketch reads one 8x8 LiDAR and one MLX90640 thermal camera
on the same ESP32.
LiDAR produces completed A/B passage events with a track ID and an
increasing event sequence. Thermal supplies supporting counts, not directions.

The integrated sketch uses a 30 mm lower distance cutoff for LiDAR. Its thermal
detector uses a 20-frame calibration, 24°C minimum, 2°C background difference,
eight-pixel minimum, and joined-blob splitting.

| File | Role |
| --- | --- |
| [integrated.ino](integrated/integrated.ino) | Runs one LiDAR plus thermal validation and publishes final counts to the wireless task. |
| [regions.hpp](integrated/src/regions.hpp) | Groups cells that share an edge or corner in either sensor grid. |
| [directionCounter.hpp](integrated/src/lidar/directionCounter.hpp) | Tracks up to two LiDAR centroids and reports their crossing directions. |
| [blobDetector.hpp](integrated/src/thermal/blobDetector.hpp) | Learns the background and counts warm regions in each complete thermal frame. |
| [WirelessCommunication.cpp](integrated/src/wireless/WirelessCommunication.cpp) | Connects to the server and exchanges status and reset commands in a separate FreeRTOS task. |
| [server.ino](server/server.ino) | Creates the Wi-Fi AP, displays received counts, and sends reset requests. |
| [WirelessCommunication.h](integrated/src/wireless/WirelessCommunication.h) | Defines Wi-Fi settings, the shared message format, and the sensor's wireless interface. |
| [passageCounter.hpp](integrated/passageCounter.hpp) | Groups completed passages, validates thermal evidence, and updates IN/OUT/occupancy or rejects unresolved groups. |
| [systemConfig.hpp](integrated/systemConfig.hpp) | Defines polling intervals, passage timing, and the starting occupancy. |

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
| Valid images with too few or unstable blobs | Wait until 2000 ms, then count each continuously observed A–middle–B or B–middle–A track in its own direction. |
| Stale or invalid input, current thermal count above 2, or an over-capacity group | Reject if unresolved at timeout. |

A skipped middle, lost observation, or a region matching both tracks disqualifies that path from
LiDAR-only approval. Distance alone never approves a passage. A group with any
unapproved passages increments REJECTED once. Thermal evidence must be at most
1500 ms old, and the last valid LiDAR observation at most 500 ms old. A maximum of eight
groups is queued. Replayed LiDAR sequence numbers are ignored; a genuine full return by
the same track has a new sequence and can count in the opposite direction. There is no
scene-wide WAIT_CLEAR state: people remaining in view cannot by themselves lock out new
completed passages. Rejected counts refer to groups, or individual events refused when
the queue is full, rather than an inferred number of people.

When the doorway has no standard LiDAR region, one connected two-cell region
can support a passage if both cells are beyond 600 mm and at least 150 mm nearer
than their calibrated backgrounds. The same track must be observed at departure,
in the middle, and at arrival. A passage that relies on a two-cell observation
requires fresh evidence of one stable thermal blob during the crossing.

This validation uses temporal count agreement, not spatial thermal/LiDAR identity matching.
Close independent passages within 200 ms can be grouped together. The setting is
`group_ms` in `systemConfig.hpp`. Stable thermal counts can merge or split people,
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
The LiDAR and thermal firmware dependencies are bundled under `integrated/src/`.
See the wiring and upload steps in the [submission guide](integrated/README.md).

## Integrated I2C Configuration

The integrated firmware uses **128-byte LiDAR transfers and 32-byte thermal reads**.
The Wire buffer is explicitly set to 128 bytes before I2C initialization. The LiDAR
packet size is set after successful sensor initialization. The thermal driver
sets the read size with `read_bytes` in `MLX90640_I2C_Driver.cpp`.

LiDAR remains at 8x8 / 15 Hz, thermal refresh remains at `0x04`, and the shared I2C
clock remains at 400 kHz. These packet-size settings do not change the sensors'
measurement frequencies or the detection/counting rules. The temporary `p` comparison,
`[perf]` output, and timing measurements have been removed.

## Wireless File Layout

The communication files follow the Lab 07 client/server layout:

```text
integrated/
  integrated.ino             # Existing sensor setup, polling, counters, and commands
  passageCounter.hpp         # Thermal validation and final counts
  systemConfig.hpp           # Sensor and counter settings
  src/regions.hpp            # Connected cells in either sensor grid
  src/lidar/                 # LiDAR tracker, hardware helpers, and bundled driver
  src/thermal/               # MLX90640 driver, frame processing, and blob detection
  src/wireless/
    WirelessCommunication.h    # Wi-Fi settings, shared message format, and sensor interface
    WirelessCommunication.cpp  # Wi-Fi task, sending status, receiving commands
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
settings at the top of `integrated/src/wireless/WirelessCommunication.h`:

- Wi-Fi AP: `team16`
- Password: `team16final`
- Server address: `192.168.4.1`, TCP port `80` (newline-delimited data, not HTTP)
- Status transmission and server display: every 500 ms

The server creates the network and the sensor joins it automatically. Powering the
server first is convenient; the client also retries when the server is unavailable.
Keep `integrated/` and `server/` together when copying the project. The server includes
`../integrated/src/wireless/WirelessCommunication.h` so both boards use the same settings and message format.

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

## Submission and development archive

Submit the complete `integrated/` and `server/` directories. The Arduino IDE
needs the ESP32 board package to compile both sketches.

The standalone sensor sketches, desktop thermal viewer, and older revisions
are stored locally in `unused/final_archive/`. Git ignores `unused/`.
