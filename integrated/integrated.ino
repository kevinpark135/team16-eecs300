#include <Arduino.h>
#include <esp_system.h>
#include "src/lidar/lidarCommon.hpp"
#include "src/lidar/combinedField.hpp"
#include "systemConfig.hpp"
#include "src/thermal/thermalCamera.hpp"
#include "src/thermal/blobDetector.hpp"
#include "src/thermal/MLX90640_I2C_Driver.h"
#include "WirelessCommunication.h"

using namespace std;

SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData lidarData;
lidar::CombinedField field;
ThermalCamera camera;
thermal::BlobDetector detector(thermal::doorwayBlobSettings(), thermal::Clock::time_point{});
const passage::CounterConfig counterConfig = settings::passageSettings();
passage::PassageCounter people(counterConfig);
bool showFov = false;
bool ready = false;
int lastThermalError = 0;
uint32_t lastThermalPoll = 0;
uint32_t lastStatusLog = 0;
uint32_t lastThermalFrame = 0;
unsigned long lidarFrames = 0;
unsigned long lidarErrors = 0;
int setupError = 0;
uint32_t bootId = 0, telemetrySequence = 0, lastTelemetry = 0;
bool rebootRequested = false;
uint32_t rebootAt = 0;
telemetry::CommandGuard commandGuard;

telemetry::Status currentStatus(uint32_t now)
{
  telemetry::Status status;
  status.boot = bootId;
  status.sequence = telemetrySequence;
  status.uptimeMs = now;
  status.in = people.entries();
  status.out = people.exits();
  status.occupancy = people.occupancy();
  status.ready = ready;
  status.setupError = setupError;
  status.calibrated = field.counter.isCalibrated();
  status.lidarFresh = lidarFrames > 0 && now - field.counter.lastFrameTime() <= counterConfig.lidarFreshMs;
  status.centroid = status.calibrated && status.lidarFresh ? field.counter.detectionCount() : -1;
  status.thermal = people.thermalCount(now);
  status.pending = people.pending();
  status.rejected = people.rejected();
  status.lidarFrames = lidarFrames;
  status.lidarErrors = lidarErrors;
  status.thermalError = lastThermalError;
  status.thermalStatus = static_cast<unsigned int>(detector.latestResult().status);
  if (ready && now - lastThermalFrame >= static_cast<uint32_t>(detector.config().staleTimeout.count()))
  {
    status.thermalStatus = static_cast<unsigned int>(thermal::DetectionStatus::Stale);
  }
  status.commandServer = commandGuard.last.server;
  status.commandId = commandGuard.last.id;
  status.appliedCommand = commandGuard.last.action;
  return status;
}

void publishStatus(uint32_t now, bool force = false)
{
  if (!force && now - lastTelemetry < settings::STATUS_LOG_MS) { return; }
  lastTelemetry = now;
  ++telemetrySequence;
  update_shared_status(currentStatus(now));
}

void applyCommand(char command)
{
  if (command == 'r')
  {
    people.resetCounts();
    field.counter.resetCounts();
    Serial.println("[reset] IN=0 OUT=0 OCCUPANCY=0; pending decisions cleared");
  }
  else if (command == 'R' && !rebootRequested)
  {
    // Publish the acknowledgement before restarting the sensor ESP32.
    rebootRequested = true;
    rebootAt = millis();
    Serial.println("[reset] Hard reset requested; restarting sensor ESP32.");
  }
  else if (command == 'g') { showFov = !showFov; }
  publishStatus(millis(), true);
}

void readLidar()
{
  if (!sensor.isDataReady())
  {
    if (sensor.lastError.lastErrorCode != SF_VL53L5CX_ERROR_TYPE::NO_ERROR)
    {
      ++lidarErrors;
    }
    return;
  }
  if (!sensor.getRangingData(&lidarData)) { ++lidarErrors; return; }
  int distances[lidar::ZONE_COUNT];
  bool valid[lidar::ZONE_COUNT];
  for (int zone = 0; zone < lidar::ZONE_COUNT; ++zone)
  {
    distances[zone] = lidarData.distance_mm[zone];
    valid[zone] = lidar::validReading(lidarData, zone);
  }
  const uint32_t now = millis();
  ++lidarFrames;
  const lidar::FrameEvents events = field.submitSingle(distances, valid, now);
  people.lidarFrame(events, field.counter.isCalibrated() && !field.counter.overflow(), now);
}

void readThermal(uint32_t now)
{
  if (now - lastThermalPoll < settings::THERMAL_POLL_MS) { return; }
  lastThermalPoll = now;
  const int status = camera.poll(now);
  if (status == 0) { return; }
  now = millis();
  if (status < 0)
  {
    lastThermalError = status;
    people.thermalFrame(0, false, now);
    return;
  }
  lastThermalError = 0;
  lastThermalFrame = now;
  const thermal::Clock::time_point timestamp{chrono::milliseconds(now)};
  const thermal::FrameResult &result = detector.processFrame(camera.temperatures(), timestamp);
  size_t count = 0;
  const bool valid = result.getBlobCount(count) && !result.dataDegraded;
  people.thermalFrame(valid ? static_cast<int>(count) : -1, valid, now);
}

void reportStatus(uint32_t now)
{
  if (now - lastStatusLog < settings::STATUS_LOG_MS) { return; }
  lastStatusLog = now;
  const telemetry::Status status = currentStatus(now);
  char text[telemetry::LINE_CAPACITY];
  if (!status.calibrated)
  {
    telemetry::formatDebug(status, text, sizeof(text));
    Serial.print(text);
    return;
  }

  if (showFov)
  {
    Serial.println();
    for (int row = 0; row < lidar::GRID_SIZE; ++row)
    {
      for (int column = 0; column < lidar::GRID_SIZE; ++column)
      {
        const int zone = lidar::rawZone(row, column, true);
        if (!status.lidarFresh) { Serial.printf("%5s ", "--"); }
        else if (!lidar::validReading(lidarData, zone)) { Serial.printf("%5s ", "X"); }
        else { Serial.printf("%5d ", static_cast<int>(lidarData.distance_mm[zone])); }
      }
      Serial.println();
    }
  }
  telemetry::formatDebug(status, text, sizeof(text));
  Serial.print(text);
}

void readCommands()
{
  while (Serial.available() > 0)
  {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r' || command == 'R' || command == 'g') { applyCommand(command); }
  }
  telemetry::Command command;
  while (read_server_command(command))
  {
    if (!rebootRequested && commandGuard.accept(command, bootId, millis())) { applyCommand(command.action); }
  }
}

void setup()
{
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  bootId = esp_random();
  if (bootId == 0) { bootId = 1; }
  if (!init_wifi_task(bootId)) { Serial.println("[wireless] Could not start communication task."); }
  publishStatus(millis(), true);
  delay(1500);
  Serial.println("[boot] integrated single LiDAR + thermal validation, serial 115200");
  if (Wire.setBufferSize(128) != 128 ||
      !Wire.begin(lidar::SDA_PIN, lidar::SCL_PIN, settings::I2C_FREQUENCY_HZ))
  {
    Serial.println("I2C setup failed.");
    setupError = -1;
    publishStatus(millis(), true);
    return;
  }
  Wire.setTimeOut(50);
  MLX90640_SetReadChunkBytes(32);
  pinMode(lidar::LPN_PIN_1, OUTPUT);
  digitalWrite(lidar::LPN_PIN_1, LOW);
  delay(200);
  Serial.printf("[setup] single LiDAR on LPn GPIO%d\r\n", lidar::LPN_PIN_1);
  const uint8_t address = lidar::wakeSensorAddress(lidar::LPN_PIN_1, lidar::SENSOR_1_ADDRESS, true);
  if (address == 0 || !lidar::beginSensor(sensor, address) ||
      !sensor.setResolution(lidar::ZONE_COUNT) ||
      !sensor.setRangingFrequency(lidar::RANGING_FREQUENCY_HZ) || !sensor.startRanging())
  {
    Serial.println("LiDAR setup failed. Check sensor power and wiring.");
    setupError = -2;
    publishStatus(millis(), true);
    return;
  }
  // The library creates its I2C object in begin(); set packet size only after success.
  sensor.setWireMaxPacketSize(128);
  int status = 0;
  for (int attempt = 1; attempt <= 3; ++attempt)
  {
    status = camera.begin();
    if (status == 0) { break; }
    Serial.printf("[setup] Thermal initialization attempt %d/3 failed: %d\n", attempt, status);
  }
  if (status != 0)
  {
    Serial.printf("Thermal setup failed: %d\n", status);
    setupError = -3;
    lastThermalError = status;
    publishStatus(millis(), true);
    return;
  }
  ready = true;
  lastThermalFrame = millis();
  publishStatus(millis(), true);
  Serial.println("Keep all views empty during background calibration.");
  Serial.println("IN=A to B (down), OUT=B to A (up). r=count reset, R=hard reset, g=toggle grid.");
  Serial.println("Thermal verifies passages first. Weak blob evidence allows a full LiDAR path after 2s.");
}

void loop()
{
  readCommands();
  if (rebootRequested && millis() - rebootAt >= 750) { Serial.flush(); ESP.restart(); }
  if (!ready) { publishStatus(millis()); delay(10); return; }
  people.update(millis());
  readLidar();
  readThermal(millis());
  people.update(millis());
  reportStatus(millis());
  publishStatus(millis());
  delay(1);
}
