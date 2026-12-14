# Room Occupancy Tracker

## Setup and Use

The doorway unit uses an ESP32 to process LiDAR and thermal readings and
send the entry, exit, and occupancy totals over Wi-Fi. A second ESP32
displays those totals and sends reset commands back to the doorway unit.

Both sketches were built in Arduino IDE with **esp32 by Espressif Systems**
version **3.3.12** and **ESP32 Dev Module** selected. Keep `integrated/` and
`server/` side by side. The sensor libraries are included in `integrated/src/`.

### Wiring the Sensor ESP32

Connect the **VL53L7CX** LiDAR on the
[ST SATEL-VL53L7 board](https://www.st.com/en/evaluation-tools/satel-vl53l7.html)
and the **MLX90640** thermal camera to the ESP32 running `integrated.ino`.
The two sensors share the SDA and SCL lines of the I²C bus and use separate
addresses.

| VL53L7CX Pin | MLX90640 Pin | Sensor ESP32 Pin |
| --- | --- | --- |
| SDA | SDA | GPIO21 |
| SCL | SCL | GPIO22 |
| LPn | — | GPIO19 |
| GND | GND | GND |

On the team PCB, the **Right LiDAR** connector routes LPn to GPIO19. Mount
the PCB with its components facing the floor and the ESP32 antenna pointing
toward the IN side of the doorway.

Use the supply voltage specified for each sensor module. Connect the server
ESP32 to a computer to read the totals and send commands over serial.

### Uploading and Running

1. Select the server ESP32's port in Arduino IDE and upload
   `server/server.ino` first so its Wi-Fi network is ready when the sensor
   board starts.
2. Switch to the sensor ESP32's port and upload `integrated/integrated.ino`.
   Keep the doorway empty during startup so the LiDAR can measure the
   floor and the camera can record the background temperature.
3. Open the server's Serial Monitor at **115200 baud**. Once the sensor
   board joins the network, the server displays IN, OUT, and OCCUPANCY on
   one line.

| Server Serial Monitor command | Action |
| --- | --- |
| `d` | Show sensor debug output |
| `D` | Show IN, OUT, and OCCUPANCY |
| `r` | Reset counts |
| `R` | Reboot the sensor ESP32 and recalibrate |

The sensor board's Serial Monitor also accepts `g` to show or hide the
LiDAR distance grid.

## Directory Structure

```text
team16-eecs300/
├── README.md                       # GitHub project guide
├── README.txt                      # Plain-text project guide
├── .gitignore                      # Local file exclusions
├── integrated/                     # Sensor ESP32 sketch
│   ├── integrated.ino
│   ├── passageCounter.hpp
│   ├── systemConfig.hpp
│   └── src/
│       ├── regions.hpp
│       ├── lidar/                   # 8x8 ranging and direction tracking
│       │   ├── counterTypes.hpp
│       │   ├── directionCounter.hpp
│       │   ├── directionSettings.hpp
│       │   ├── lidarCommon.hpp
│       │   └── sparkfun/            # Bundled LiDAR library and license
│       ├── thermal/                 # Frame acquisition and blob detection
│       │   ├── blobDetector.hpp
│       │   ├── thermalCamera.cpp
│       │   ├── thermalCamera.hpp
│       │   ├── MLX90640_API.cpp
│       │   ├── MLX90640_API.h
│       │   ├── MLX90640_I2C_Driver.cpp
│       │   ├── MLX90640_I2C_Driver.h
│       │   └── LICENSE
│       └── wireless/                # Shared protocol and sensor Wi-Fi task
│           ├── WirelessCommunication.cpp
│           └── WirelessCommunication.h
└── server/                         # Display ESP32 sketch
    └── server.ino
```

## Understanding the Code

### Suggested Reading Order

Start at the sensor sketch and follow a crossing through the two sensor
readings, the counting decision, and the server display.

1. [integrated.ino](integrated/integrated.ino) ties the two sensors together.
   `setup()` initializes them. In `loop()`, the ESP32 checks for new
   readings, processes pending crossings, and publishes the latest totals.
2. `read_lidar()` uses `lidarCommon.hpp` to arrange the distances in an
   8 × 8 grid. The tracker in
   [directionCounter.hpp](integrated/src/lidar/directionCounter.hpp)
   follows the center of each detected object across frames. A crossing
   from the top of the grid (zone A) to the bottom (zone B) is an entry
   candidate. Travel from B to A produces an exit candidate.
3. `read_thermal()` uses `thermalCamera.cpp` to assemble the two halves of
   a temperature image. [blobDetector.hpp](integrated/src/thermal/blobDetector.hpp)
   counts warm regions in the complete image. Both detectors use
   `collect_region()` in `regions.hpp` to group neighboring cells.
4. In [passageCounter.hpp](integrated/passageCounter.hpp), `lidar_frame()`
   receives crossing candidates and `thermal_frame()` records the number
   of warm regions. `update()` checks pending crossings before and after
   the sensor reads so a new image can confirm a crossing in the same pass
   through `loop()`. When the two-second window closes without thermal
   confirmation, the counter can still accept a regular crossing if LiDAR
   observed the full path and both sensors still have usable readings.
   `systemConfig.hpp` defines the timing.
5. `report_status()` in `integrated.ino` passes the totals to
   `WirelessCommunication.cpp`, which sends them over Wi-Fi.
   [server.ino](server/server.ino) displays the totals and sends reset requests
   back to the sensor board. `WirelessCommunication.h` defines the messages
   shared by both sketches.

### Main File Roles

| File | Role |
| --- | --- |
| [integrated.ino](integrated/integrated.ino) | Initializes and reads both sensors, runs the counter, and publishes status. |
| [passageCounter.hpp](integrated/passageCounter.hpp) | Validates LiDAR crossings using thermal evidence and maintains IN, OUT, and OCCUPANCY. |
| [systemConfig.hpp](integrated/systemConfig.hpp) | Defines sensor polling, passage timing, and starting occupancy. |
| [regions.hpp](integrated/src/regions.hpp) | Groups neighboring cells in either sensor grid. |
| [lidarCommon.hpp](integrated/src/lidar/lidarCommon.hpp) | Configures the LiDAR and checks ranging data. |
| [directionSettings.hpp](integrated/src/lidar/directionSettings.hpp) and [counterTypes.hpp](integrated/src/lidar/counterTypes.hpp) | Define grid orientation, detection settings, and tracking data. |
| [directionCounter.hpp](integrated/src/lidar/directionCounter.hpp) | Tracks LiDAR centroids and reports crossing directions. |
| [thermalCamera.cpp](integrated/src/thermal/thermalCamera.cpp) and [thermalCamera.hpp](integrated/src/thermal/thermalCamera.hpp) | Read thermal subpages and assemble temperature frames. |
| [blobDetector.hpp](integrated/src/thermal/blobDetector.hpp) | Calibrates the thermal background and counts warm regions in each frame. |
| [WirelessCommunication.h](integrated/src/wireless/WirelessCommunication.h) | Defines shared Wi-Fi settings, status messages, and reset commands. |
| [WirelessCommunication.cpp](integrated/src/wireless/WirelessCommunication.cpp) | Sends sensor status and receives reset commands in a FreeRTOS task. |
| [server.ino](server/server.ino) | Hosts the Wi-Fi network, displays counts, and sends reset requests. |

## Libraries and Sources

- SparkFun Electronics, **SparkFun VL53L5CX Arduino Library**, version 1.0.3.
  The LiDAR sketch uses the bundled SparkFun library and STMicroelectronics
  ranging driver to read the VL53L7CX. The source and
  [license notices](integrated/src/lidar/sparkfun/LICENSE.md) are in
  `integrated/src/lidar/sparkfun/`.
  [SparkFun upstream repository](https://github.com/sparkfun/SparkFun_VL53L5CX_Arduino_Library)
- Melexis N.V., **MLX90640 Library**. The library converts raw camera
  readings to temperatures. The copy in `integrated/src/thermal/` includes
  Team 16's ESP32 I²C driver and changes that let the ESP32 keep reading the
  LiDAR while waiting for the next thermal subpage.
  [Apache 2.0 license](integrated/src/thermal/LICENSE)
  [Melexis upstream repository](https://github.com/melexis/mlx90640-library)
- Espressif Systems, **Arduino core for ESP32**, version 3.3.12. Both sketches
  use the Arduino, Wire, Wi-Fi, and FreeRTOS APIs from this board package.
  [Espressif release](https://github.com/espressif/arduino-esp32/releases/tag/3.3.12)
