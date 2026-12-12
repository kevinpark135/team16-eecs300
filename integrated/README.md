# Running the two-ESP32 people counter

Keep the complete `integrated` and `server` folders next to each other. Install
Arduino IDE and the **esp32 by Espressif Systems** board package. The sketches
were built with version **3.3.12** using **ESP32 Dev Module**. The sensor drivers
are included under `integrated/src`.

## Wiring the sensor ESP32

Use the Right LiDAR header. Mount the PCB with the components facing the floor
and the ESP32 antenna pointing toward the IN side of the doorway.

| Signal | ESP32 connection |
| --- | --- |
| LiDAR SDA and MLX90640 SDA | GPIO21 |
| LiDAR SCL and MLX90640 SCL | GPIO22 |
| LiDAR LPn (Right LiDAR header) | GPIO19 |
| Both sensor grounds | GND |

Power each sensor according to its module's supply rating. The server ESP32
requires only power and a serial connection for the display and commands.

## Uploading and running

1. Open `server/server.ino`, select the server ESP32's port, and upload it.
2. Open `integrated/integrated.ino`, select the sensor ESP32's port, and upload
   it. Keep the doorway empty while both sensors calibrate.
3. Open the server's Serial Monitor at **115200 baud**. The two ESP32s connect
   directly over Wi-Fi. Both sketches use the settings in
   `integrated/src/wireless/WirelessCommunication.h`.

| Server Serial Monitor command | Action |
| --- | --- |
| `d` | Show sensor debug output |
| `D` | Show IN, OUT, and OCCUPANCY |
| `r` | Reset counts |
| `R` | Reboot the sensor ESP32 and recalibrate |

The bundled VL53L5CX driver is from SparkFun VL53L5CX Arduino Library 1.0.3.
Its license and STMicroelectronics notices are under `src/lidar/sparkfun`.
The MLX90640 source notices and Apache 2.0 license are under `src/thermal`.
