# Room Occupancy Tracker

## Setup and use

Keep `integrated/` and `server/` side by side. Install Arduino IDE and the
**esp32 by Espressif Systems** board package. Both sketches were built with
version **3.3.12** and the **ESP32 Dev Module** board selection. The sensor
libraries are included under `integrated/src/`.

### Wiring the sensor ESP32

Use the Right LiDAR header. Mount the PCB with the components facing the floor
and the ESP32 antenna pointing toward the IN side of the doorway.

| Signal | ESP32 connection |
| --- | --- |
| LiDAR SDA and MLX90640 SDA | GPIO21 |
| LiDAR SCL and MLX90640 SCL | GPIO22 |
| LiDAR LPn (Right LiDAR header) | GPIO19 |
| Both sensor grounds | GND |

Power each sensor according to its module's supply rating. The server ESP32
requires power and a serial connection for the display and commands.

### Uploading and running

1. Open `server/server.ino`, select the server ESP32's port, and upload it.
2. Open `integrated/integrated.ino`, select the sensor ESP32's port, and upload
   it. Keep the doorway empty while both sensors calibrate.
3. Open the server's Serial Monitor at **115200 baud**. The sensor ESP32 joins
   the server's Wi-Fi network automatically. The server displays IN, OUT, and
   OCCUPANCY on one line.

| Server Serial Monitor command | Action |
| --- | --- |
| `d` | Show sensor debug output |
| `D` | Show IN, OUT, and OCCUPANCY |
| `r` | Reset counts |
| `R` | Reboot the sensor ESP32 and recalibrate |

On the sensor's own Serial Monitor, `g` toggles the LiDAR grid.

## Directory structure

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

## How the code works together

Start at `loop()` in `integrated.ino` and follow one person through the doorway.

1. `read_lidar()` uses `lidarCommon.hpp` to put distances in an 8x8 grid.
   `directionCounter.hpp` follows the person's position across the grid.
   Moving from the top of the grid (A) to the bottom (B) gives an IN
   crossing. The reverse gives OUT.
2. `read_thermal()` gets a complete image from `thermalCamera.cpp`.
   `blobDetector.hpp` counts warm patches in the image. Both detectors use
   `collect_region()` in `regions.hpp` to group neighboring cells.
3. `PassageCounter` in `passageCounter.hpp` checks the crossing against recent
   camera counts. When it accepts one IN crossing, IN and OCCUPANCY each
   go up by one. The timing rules are in `systemConfig.hpp`.
4. `report_status()` passes the totals to `WirelessCommunication.cpp`, which
   sends them to `server.ino` over Wi-Fi. Reset commands travel back to
   `integrated.ino`. Both boards use `WirelessCommunication.h` to read and
   write these messages.

## Main file roles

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

## Libraries and sources

- SparkFun Electronics, **SparkFun VL53L5CX Arduino Library**, version 1.0.3.
  Provides the LiDAR interface and bundles the STMicroelectronics ranging
  driver. Source and [license notices](integrated/src/lidar/sparkfun/LICENSE.md)
  are included in `integrated/src/lidar/sparkfun/`.
  [SparkFun upstream repository](https://github.com/sparkfun/SparkFun_VL53L5CX_Arduino_Library)
- Melexis N.V., **MLX90640 Library**. Provides the thermal sensor API and
  temperature calculations. The bundled copy in `integrated/src/thermal/`
  includes Team 16 changes for nonblocking frame polling and the ESP32 I²C
  driver. [Apache 2.0 license](integrated/src/thermal/LICENSE) ·
  [Melexis upstream repository](https://github.com/melexis/mlx90640-library)
- Espressif Systems, **Arduino core for ESP32**, version 3.3.12. The Arduino
  board package provides the Arduino, Wire, Wi-Fi, and FreeRTOS APIs used by
  the sketches. [Espressif release](https://github.com/espressif/arduino-esp32/releases/tag/3.3.12)
