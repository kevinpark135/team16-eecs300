#include "WirelessCommunication.h"
#include <Arduino.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

using namespace std;

namespace {
/*
 * FreeRTOS runs network_task alongside the sensor loop. Each queue passes
 * a copy so the two tasks can work at different speeds.
 * Status goes from the sensor loop to Wi-Fi. Reset commands go the other way.
 */
QueueHandle_t status_queue = nullptr;
QueueHandle_t command_queue = nullptr;
uint32_t sensor_boot = 0;

void send_status(WiFiClient &client) {
  telemetry::Status status;
  // Peek leaves the latest totals available if we need to send them again.
  if (xQueuePeek(status_queue, &status, 0) != pdTRUE) { return; }
  status.rssi = WiFi.RSSI();
  char line[telemetry::line_capacity];
  const unsigned int size = telemetry::format_status(status, line, sizeof(line));
  // If only part of a line went out, reconnect before sending another line.
  if (size == 0 || client.print(line) != size) { client.stop(); }
}

void receive_commands(WiFiClient &client, telemetry::LineBuffer &input) {
  for (unsigned int i = 0; i < telemetry::line_capacity && client.available(); ++i) {
    if (!input.push(static_cast<char>(client.read()))) { continue; }
    telemetry::Command command;
    if (telemetry::parse_command(input.line(), command) && command.target_boot == sensor_boot) {
      xQueueSend(command_queue, &command, 0);
    }
  }
}

// Only this task waits for network connections. The sensor loop can keep polling.
void network_task(void *) {
  const uint32_t wifi_retry_ms = 5000;
  const uint32_t tcp_retry_ms = 1000;
  const int connect_timeout_ms = 250;
  const IPAddress server_address(wireless_config::server_ip);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(wireless_config::ssid, wireless_config::password);
  WiFiClient client;
  telemetry::LineBuffer input;
  uint32_t last_wifi_retry = millis();
  uint32_t last_connect = millis() - tcp_retry_ms;
  uint32_t last_send = 0;

  while (true) {
    const uint32_t now = millis();
    /*
     * First join the server's Wi-Fi network. Then open a TCP connection
     * to exchange lines of text. Either connection can drop and need a retry.
     */
    if (WiFi.status() != WL_CONNECTED) {
      client.stop();
      input.reset();
      if (now - last_wifi_retry >= wifi_retry_ms) {
        WiFi.reconnect();
        last_wifi_retry = now;
      }
    } else if (!client.connected() && now - last_connect >= tcp_retry_ms) {
      client.stop();
      input.reset();
      last_connect = now;
      if (client.connect(server_address, wireless_config::port, connect_timeout_ms)) {
        client.setNoDelay(true);
        // Send the first update immediately after connecting.
        last_send = now - wireless_config::send_ms;
      }
    }

    if (client.connected()) {
      if (now - last_send >= wireless_config::send_ms) {
        send_status(client);
        last_send = now;
      }
      receive_commands(client, input);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
} // namespace

bool init_wifi_task(uint32_t boot) {
  sensor_boot = boot;
  // Each new status replaces the old one. Commands wait in arrival order.
  status_queue = xQueueCreate(1, sizeof(telemetry::Status));
  command_queue = xQueueCreate(4, sizeof(telemetry::Command));
#if CONFIG_FREERTOS_UNICORE
  const int network_core = 0;
#else
  // On a two-core ESP32, put Wi-Fi on the core opposite Arduino's loop().
  const int network_core = 1 - ARDUINO_RUNNING_CORE;
#endif
  if (status_queue && command_queue &&
      xTaskCreatePinnedToCore(network_task, "wireless", 8192, nullptr, 1,
                              nullptr, network_core) == pdPASS) {
    return true;
  }
  if (status_queue) { vQueueDelete(status_queue); }
  if (command_queue) { vQueueDelete(command_queue); }
  status_queue = command_queue = nullptr;
  return false;
}

void update_shared_status(const telemetry::Status &status) {
  if (status_queue) { xQueueOverwrite(status_queue, &status); }
}

bool read_server_command(telemetry::Command &command) {
  return command_queue && xQueueReceive(command_queue, &command, 0) == pdTRUE;
}
