#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include "passageCounter.hpp"
#include "src/lidar/directionCounter.hpp"
#include "src/lidar/lidarCommon.hpp"
#include "src/thermal/blobDetector.hpp"
#include "src/thermal/thermalCamera.hpp"
#include "src/wireless/WirelessCommunication.h"
#include "systemConfig.hpp"

using namespace std;

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData lidar_data;
lidar::Tracker tracker;
ThermalCamera camera;
thermal::BlobDetector detector;
passage::PassageCounter people;

telemetry::Status status;
uint32_t last_poll = 0, thermal_at = 0;
uint32_t last_log = 0, last_publish = 0;
bool show_grid = false;
bool rebooting = false;
uint32_t reboot_at = 0;

void read_lidar() {
  if (!sensor.isDataReady()) {
    if (sensor.lastError.lastErrorCode != SF_VL53L5CX_ERROR_TYPE::NO_ERROR) {
      ++status.lidar_errors;
    }
    return;
  }
  if (!sensor.getRangingData(&lidar_data)) {
    ++status.lidar_errors;
    return;
  }

  int distances[lidar::zone_count];
  bool valid[lidar::zone_count];
  for (int row = 0; row < lidar::grid_size; ++row) {
    for (int col = 0; col < lidar::grid_size; ++col) {
      const int cell = row * lidar::grid_size + col;
      const int zone = lidar::raw_zone(row, col);
      distances[cell] = lidar_data.distance_mm[zone];
      valid[cell] = lidar::valid_reading(lidar_data, zone);
    }
  }
  ++status.lidar_frames;
  const uint32_t now = millis();
  const lidar::FrameEvents events = tracker.process_frame(distances, valid, now);
  people.lidar_frame(events, tracker.calibrated() && !tracker.overflow(), now);
}

void read_thermal() {
  const uint32_t now = millis();
  if (now - last_poll < settings::thermal_poll_ms) { return; }
  last_poll = now;
  const int result = camera.poll(now);
  if (result == 0) { return; }
  if (result < 0) {
    status.thermal_error = result;
    people.thermal_frame(-1, millis());
    return;
  }
  status.thermal_error = 0;
  thermal_at = millis();
  const int blobs = detector.process_frame(camera.temperatures());
  people.thermal_frame(blobs, thermal_at);
}

void print_grid() {
  Serial.println();
  for (int row = 0; row < lidar::grid_size; ++row) {
    for (int col = 0; col < lidar::grid_size; ++col) {
      const int zone = lidar::raw_zone(row, col);
      if (!status.lidar_fresh) { Serial.printf("%5s ", "--"); }
      else if (!lidar::valid_reading(lidar_data, zone)) { Serial.printf("%5s ", "X"); }
      else { Serial.printf("%5d ", static_cast<int>(lidar_data.distance_mm[zone])); }
    }
    Serial.println();
  }
}

// Build one snapshot for local output and the separate Wi-Fi task.
void update_status(uint32_t now) {
  status.uptime_ms = now;
  status.in = people.entries();
  status.out = people.exits();
  status.occupancy = people.occupancy();
  status.pending = people.pending();
  status.rejected = people.rejected();
  status.calibrated = tracker.calibrated();
  status.lidar_fresh = status.lidar_frames > 0 &&
                       now - tracker.last_frame_time() <= settings::lidar_fresh_ms;
  status.centroid = status.calibrated && status.lidar_fresh ? tracker.count() : -1;
  status.thermal = people.thermal_count(now);
  const bool stale = status.ready && now - thermal_at >= thermal::stale_ms;
  status.thermal_status = static_cast<unsigned>(stale ? thermal::Status::Stale : detector.status());
}

// Publish setup changes and command acknowledgements immediately.
void report_status(bool force = false) {
  const uint32_t now = millis();
  const bool log = status.ready && !force && now - last_log >= settings::log_ms;
  const bool send = force || now - last_publish >= settings::log_ms;
  if (!log && !send) { return; }

  update_status(now);
  if (log) {
    last_log = now;
    if (show_grid && status.calibrated) { print_grid(); }
    char text[telemetry::line_capacity];
    telemetry::format_debug(status, text, sizeof(text));
    Serial.print(text);
  }
  if (send) {
    last_publish = now;
    ++status.sequence;
    update_shared_status(status);
  }
}

void apply_command(char command) {
  if (command == 'r') {
    people.reset_counts();
    Serial.println("[reset] IN=0 OUT=0 OCCUPANCY=0; pending decisions cleared");
  } else if (command == 'R' && !rebooting) {
    rebooting = true;
    reboot_at = millis();
    Serial.println("[reset] Hard reset requested; restarting sensor ESP32.");
  } else if (command == 'g') {
    show_grid = !show_grid;
  }
  report_status(true);
}

void read_commands() {
  while (Serial.available() > 0) {
    const char key = static_cast<char>(Serial.read());
    if (telemetry::valid_action(key) || key == 'g') { apply_command(key); }
  }
  telemetry::Command command;
  while (read_server_command(command)) {
    if (!rebooting && telemetry::accept_command(command, status, millis())) {
      apply_command(command.action);
    }
  }
}

// EFFECTS: Starts the shared bus and sensors. Returns the failed setup stage or zero.
int start_sensors() {
  const int buffer_bytes = 128;
  if (Wire.setBufferSize(buffer_bytes) != buffer_bytes ||
      !Wire.begin(lidar::sda_pin, lidar::scl_pin, settings::i2c_hz)) {
    Serial.println("I2C setup failed.");
    return -1;
  }
  Wire.setTimeOut(50);
  if (!lidar::begin_sensor(sensor)) {
    Serial.println("LiDAR setup failed. Check sensor power and wiring.");
    return -2;
  }
  sensor.setWireMaxPacketSize(buffer_bytes);

  for (int attempt = 1; attempt <= 3; ++attempt) {
    status.thermal_error = camera.begin();
    if (status.thermal_error == 0) { return 0; }
    Serial.printf("[setup] Thermal initialization attempt %d/3 failed: %d\n",
                  attempt, status.thermal_error);
  }
  Serial.printf("Thermal setup failed: %d\n", status.thermal_error);
  return -3;
}

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  status.boot = esp_random();
  if (status.boot == 0) { status.boot = 1; }
  if (!init_wifi_task(status.boot)) { Serial.println("[wireless] Could not start communication task."); }
  report_status(true);
  delay(1500);
  Serial.println("[boot] integrated single LiDAR + thermal validation, serial 115200");

  status.setup_error = start_sensors();
  status.ready = status.setup_error == 0;
  thermal_at = millis();
  report_status(true);
  if (!status.ready) { return; }
  Serial.println("Keep all views empty during background calibration.");
  Serial.println("IN=A to B (down), OUT=B to A (up). r=count reset, R=hard reset, g=toggle grid.");
  Serial.println("Thermal verifies passages first. Weak blob evidence allows a full LiDAR path after 2s.");
}

void loop() {
  read_commands();
  if (rebooting && millis() - reboot_at >= settings::reboot_delay_ms) {
    Serial.flush();
    ESP.restart();
  }
  if (status.ready) {
    // Resolve expired groups before new evidence arrives, then check the new frames.
    people.update(millis());
    read_lidar();
    read_thermal();
    people.update(millis());
  }
  report_status();
  delay(status.ready ? 1 : 10);
}
