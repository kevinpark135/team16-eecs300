#include "WirelessCommunication.h"
#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace {
QueueHandle_t statusQueue = nullptr;
QueueHandle_t commandQueue = nullptr;
std::uint32_t sensorBoot = 0;

void networkTask(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(wireless_config::SSID, wireless_config::PASSWORD);
  WiFiClient client;
  telemetry::LineBuffer input;
  std::uint32_t lastConnect = millis() - 1000;
  std::uint32_t lastSend = millis() - wireless_config::SEND_MS;
  std::uint32_t lastWifiRetry = millis();
  for (;;) {
    const std::uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      client.stop();
      input.reset();
      if (now - lastWifiRetry >= 5000) { WiFi.reconnect(); lastWifiRetry = now; }
    } else {
      if (!client.connected() && now - lastConnect >= 1000) {
        client.stop();
        input.reset();
        lastConnect = now;
        if (client.connect(IPAddress(192, 168, 4, 1), wireless_config::PORT, 250)) {
          client.setNoDelay(true);
          lastSend = now - wireless_config::SEND_MS;
        }
      }
      // Only the Wi-Fi task waits for networking. The sensor loop never waits.
      if (client.connected() && now - lastSend >= wireless_config::SEND_MS) {
        telemetry::Status status;
        if (xQueuePeek(statusQueue, &status, 0) == pdTRUE) {
          status.rssi = WiFi.RSSI();
          char line[telemetry::LINE_CAPACITY];
          const unsigned int size = telemetry::formatStatus(status, line, sizeof(line));
          if (size == 0 || client.write(reinterpret_cast<const uint8_t *>(line), size) != size) {
            client.stop();
          }
        }
        lastSend = now;
      }
      for (unsigned int bytes = 0; bytes < telemetry::LINE_CAPACITY && client.available(); ++bytes) {
        if (!input.push(static_cast<char>(client.read()))) { continue; }
        telemetry::Command command;
        if (telemetry::parseCommand(input.line(), command) && command.targetBoot == sensorBoot) {
          xQueueSend(commandQueue, &command, 0);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
}

bool init_wifi_task(std::uint32_t boot) {
  sensorBoot = boot;
  statusQueue = xQueueCreate(1, sizeof(telemetry::Status));
  commandQueue = xQueueCreate(4, sizeof(telemetry::Command));
  if (statusQueue == nullptr || commandQueue == nullptr) {
    if (statusQueue != nullptr) { vQueueDelete(statusQueue); statusQueue = nullptr; }
    if (commandQueue != nullptr) { vQueueDelete(commandQueue); commandQueue = nullptr; }
    return false;
  }
#if CONFIG_FREERTOS_UNICORE
  const int networkCore = 0;
#else
  const int networkCore = !ARDUINO_RUNNING_CORE;
#endif
  if (xTaskCreatePinnedToCore(networkTask, "wireless", 8192, nullptr, 1, nullptr, networkCore) == pdPASS) { return true; }
  vQueueDelete(statusQueue);
  vQueueDelete(commandQueue);
  statusQueue = commandQueue = nullptr;
  return false;
}

void update_shared_status(const telemetry::Status &status) {
  if (statusQueue != nullptr) { xQueueOverwrite(statusQueue, &status); }
}

bool read_server_command(telemetry::Command &command) {
  return commandQueue != nullptr && xQueueReceive(commandQueue, &command, 0) == pdTRUE;
}
