#include <Arduino.h>
#include "../integrated/lidarCommon.hpp"
#include "../integrated/combinedField.hpp"
#include "../integrated/systemConfig.hpp"
#include "../integrated/thermalCamera.hpp"
#include "../integrated/blobDetector.hpp"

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
std::uint32_t lastThermalPoll = 0;
std::uint32_t lastStatusLog = 0;
unsigned long lidarFrames = 0;
unsigned long lidarErrors = 0;

void readLidar()
{
  if (!sensor.isDataReady())
  {
    if (sensor.lastError.lastErrorCode != SF_VL53L5CX_ERROR_TYPE::NO_ERROR) { ++lidarErrors; }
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
  const std::uint32_t now = millis();
  ++lidarFrames;
  const lidar::FrameEvents events = field.submitSingle(distances, valid, now);
  people.lidarFrame(events, field.counter.isCalibrated() && !field.counter.overflow(), now);
}

void readThermal(std::uint32_t now)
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
  const thermal::Clock::time_point timestamp{std::chrono::milliseconds(now)};
  const thermal::FrameResult &result = detector.processFrame(camera.temperatures(), timestamp);
  std::size_t count = 0;
  const bool valid = result.getBlobCount(count) && !result.dataDegraded;
  people.thermalFrame(valid ? static_cast<int>(count) : -1, valid, now);
}

void reportStatus(std::uint32_t now)
{
  if (now - lastStatusLog < settings::STATUS_LOG_MS) { return; }
  lastStatusLog = now;
  if (!field.counter.isCalibrated())
  {
    Serial.printf("[calibration] LiDAR frames=%lu errors=%lu thermal=%s\r\n",
                  lidarFrames, lidarErrors, thermal::statusName(detector.latestResult().status));
    return;
  }

  const bool fresh = now - field.counter.lastFrameTime() <= counterConfig.lidarFreshMs;
  if (showFov)
  {
    Serial.println();
    for (int row = 0; row < lidar::GRID_SIZE; ++row)
    {
      for (int column = 0; column < lidar::GRID_SIZE; ++column)
      {
        const int zone = lidar::rawZone(row, column, true);
        if (!fresh) { Serial.printf("%5s ", "--"); }
        else if (!lidar::validReading(lidarData, zone)) { Serial.printf("%5s ", "X"); }
        else { Serial.printf("%5d ", static_cast<int>(lidarData.distance_mm[zone])); }
      }
      Serial.println();
    }
  }
  Serial.printf("RUNNING COUNT | IN: %-10luOUT: %-10luCENTROID: ", people.entries(), people.exits());
  if (fresh) { Serial.printf("%-10d", field.counter.detectionCount()); }
  else { Serial.printf("%-10s", "--"); }
  Serial.printf("OCCUPANCY: %-10ldTHERMAL: ", people.occupancy());
  const int thermalCount = people.thermalCount(now);
  if (thermalCount >= 0) { Serial.print(thermalCount); }
  else { Serial.print("--"); }
  Serial.printf("    PENDING: %d    REJECTED: %lu", people.pending(), people.rejected());
  if (lastThermalError != 0) { Serial.printf("    thermalError=%d", lastThermalError); }
  Serial.println();
}

void readCommands()
{
  while (Serial.available() > 0)
  {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r')
    {
      people.resetCounts();
      field.counter.resetCounts();
      Serial.println("[reset] IN=0 OUT=0 OCCUPANCY=0; pending decisions cleared");
    }
    else if (command == 'R')
    {
      field = lidar::CombinedField{};
      people = passage::PassageCounter(counterConfig);
      detector.reset(thermal::Clock::time_point{std::chrono::milliseconds(millis())});
      camera.resetPending();
      lidarFrames = lidarErrors = 0;
      lastThermalError = 0;
      Serial.println("[reset] Keep all views empty for LiDAR and thermal calibration.");
    }
    else if (command == 'g') { showFov = !showFov; }
  }
}

void setup()
{
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  delay(1500);
  Serial.println("[boot] integrated single LiDAR + thermal validation, serial 115200");
  if (!Wire.begin(lidar::SDA_PIN, lidar::SCL_PIN, settings::I2C_FREQUENCY_HZ))
  {
    Serial.println("I2C setup failed.");
    return;
  }
  Wire.setTimeOut(50);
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
    return;
  }
  const int status = camera.begin();
  if (status != 0)
  {
    Serial.printf("Thermal setup failed: %d\n", status);
    return;
  }
  ready = true;
  Serial.println("Keep all views empty during background calibration.");
  Serial.println("IN=A to B (down), OUT=B to A (up). r=count reset, R=recalibrate, g=toggle grid.");
  Serial.println("Thermal verifies completed LiDAR passages; conflicts wait, then reject.");
}

void loop()
{
  readCommands();
  if (!ready) { delay(100); return; }
  people.update(millis());
  readLidar();
  readThermal(millis());
  people.update(millis());
  reportStatus(millis());
  delay(1);
}
