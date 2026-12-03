#include "lidarCommon.hpp"
#include "combinedField.hpp"
#include "lidarDiagnostics.hpp"

const lidar::FieldMask FIELD_MASK;
const lidar::MultiObjectConfig COUNTER_SETTINGS;
lidar::CombinedField field{FIELD_MASK, COUNTER_SETTINGS};
LidarDiagnostics diagnostics;
SparkFun_VL53L5CX sensor;
VL53L5CX_ResultsData sensorData;

constexpr unsigned long I2C_FREQUENCY_HZ = 400000;
constexpr unsigned long STATUS_INTERVAL_MS = 200;
constexpr unsigned long FRAME_STALE_MS = 500;
constexpr int INT_PIN = 27;
bool sensorReady = false;
bool showFov = true;
unsigned long frames = 0, errors = 0;
unsigned long lastFrameAt = 0, lastStatusAt = 0;
volatile unsigned long interrupts = 0;

void IRAM_ATTR onSensorInterrupt()
{
  interrupts = interrupts + 1;
}

void readFrame()
{
  if (!sensor.isDataReady())
  {
    if (sensor.lastError.lastErrorCode != SF_VL53L5CX_ERROR_TYPE::NO_ERROR) { ++errors; }
    return;
  }
  if (!sensor.getRangingData(&sensorData)) { ++errors; return; }

  int distances[lidar::ZONE_COUNT];
  bool valid[lidar::ZONE_COUNT];
  for (int zone = 0; zone < lidar::ZONE_COUNT; ++zone)
  {
    distances[zone] = sensorData.distance_mm[zone];
    valid[zone] = lidar::validReading(sensorData, zone);
  }
  ++frames;
  lastFrameAt = millis();
  field.submitSingle(distances, valid, lastFrameAt);
}

void printStatus(unsigned long now)
{
  if (!field.counter.isCalibrated())
  {
    Serial.printf("[calibration] frames=%lu errors=%lu", frames, errors);
    if (diagnostics.enabled) { Serial.printf(" | GPIO%d interrupts=%lu", INT_PIN, interrupts); }
    Serial.println();
    return;
  }

  const bool fresh = frames > 0 && now - lastFrameAt <= FRAME_STALE_MS;
  if (showFov)
  {
    Serial.println();
    for (int row = 0; row < lidar::GRID_SIZE; ++row)
    {
      for (int column = 0; column < lidar::GRID_SIZE; ++column)
      {
        // Keep the orientation of the GPIO26 view in the dual sketch.
        const int zone = lidar::rawZone(row, column, true);
        if (!fresh) { Serial.printf("%5s ", "--"); }
        else if (!field.cellEnabled(true, row, column)) { Serial.printf("%5s ", "M"); }
        else if (!lidar::validReading(sensorData, zone)) { Serial.printf("%5s ", "X"); }
        else { Serial.printf("%5d ", static_cast<int>(sensorData.distance_mm[zone])); }
      }
      Serial.println();
    }
  }
  Serial.printf("RUNNING COUNT | IN: %-15luOUT: %-15luCENTROID: ",
                field.counter.getInCount(), field.counter.getOutCount());
  if (fresh) { Serial.printf("%-15d", field.counter.detectionCount()); }
  else { Serial.printf("%-15s", "--"); }
  Serial.printf("OCCUPANCY: %ld\r\n", field.counter.getOccupancy());
  diagnostics.print(field, now);
  if (showFov) { Serial.println(); }
}

void setup()
{
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  delay(1500);
  Serial.println("[boot] single LiDAR bench test, serial 115200");

  if (!Wire.begin(lidar::SDA_PIN, lidar::SCL_PIN, I2C_FREQUENCY_HZ))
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
  sensorReady = address != 0 && lidar::beginSensor(sensor, address) &&
                sensor.setResolution(lidar::ZONE_COUNT) &&
                sensor.setRangingFrequency(lidar::RANGING_FREQUENCY_HZ) && sensor.startRanging();
  if (!sensorReady)
  {
    Serial.println("Could not start LiDAR. Check wiring and reset.");
    return;
  }

  pinMode(INT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onSensorInterrupt, FALLING);
  Serial.println("Keep the entire field empty and wait for background calibration to finish.");
  Serial.println("IN=down, OUT=up. r resets counts; R recalibrates; d toggles diagnostics; g toggles the grid.");
}

void loop()
{
  if (!sensorReady)
  {
    const unsigned long now = millis();
    if (now - lastStatusAt >= 2000)
    {
      lastStatusAt = now;
      Serial.println("[error] sensor setup failed; check wiring and reset the board");
    }
    delay(100);
    return;
  }

  while (Serial.available() > 0)
  {
    const char command = static_cast<char>(Serial.read());
    if (command == 'r')
    {
      field.counter.resetCounts();
      Serial.println("[reset] IN=0 OUT=0 OCCUPANCY=0");
    }
    else if (command == 'R')
    {
      field = lidar::CombinedField{FIELD_MASK, COUNTER_SETTINGS};
      frames = errors = 0;
      Serial.println("[reset] Keep the entire field empty; leave the sensor mounting fixed.");
    }
    else if (command == 'd') { diagnostics.enabled = !diagnostics.enabled; }
    else if (command == 'g') { showFov = !showFov; }
  }

  readFrame();
  const unsigned long now = millis();
  if (now - lastStatusAt >= STATUS_INTERVAL_MS)
  {
    lastStatusAt = now;
    printStatus(now);
  }
  delay(1);
}
