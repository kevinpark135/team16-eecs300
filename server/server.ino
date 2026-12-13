#include <Arduino.h>
#include <WiFi.h>
#include <esp_system.h>
#include "../integrated/src/wireless/WirelessCommunication.h"

using namespace std;

/*
 * This ESP32 hosts the Wi-Fi network and displays the sensor's latest totals.
 * Replacing the whole status keeps a repeated message from adding people twice.
 */
class ServerState {
 public:
  const telemetry::Status &latest() const { return status; }

  bool online(uint32_t now) const {
    // A connection can stay open after updates stop. Check the last new message.
    return status.boot != 0 && now - received_at <= wireless_config::stale_ms;
  }

  bool counts_available(uint32_t now) const {
    return online(now) && reset != Reset::Rebooting;
  }

  /*
   * REQUIRES: next passed parse_status, including its nonzero boot ID.
   * EFFECTS: Replace the snapshot only when fresh. A new boot ends any old reset.
   */
  void accept(const telemetry::Status &next, uint32_t now) {
    if (next.boot != status.boot) {
      reset = Reset::Idle;
    } else if (static_cast<int32_t>(next.sequence - status.sequence) <= 0) {
      return;
    }
    status = next;
    received_at = now;
    /*
     * The sensor includes its last accepted command in each status.
     * After a hard reset, hide the old counts while waiting for the new boot ID.
     */
    if (reset == Reset::Pending && status.command_server == command.server &&
        status.command_id == command.id && status.last_action == command.action) {
      reset = command.action == 'R' ? Reset::Rebooting : Reset::Idle;
    }
  }

  bool request(char action, uint32_t server, uint32_t id, uint32_t now) {
    if (!telemetry::valid_action(action) || !online(now) || reset != Reset::Idle) { return false; }
    /*
     * The boards started at different times. The sensor checks the deadline
     * on its clock, while this server uses command_at to stop retrying.
     */
    command = {server, id, status.boot, action, status.uptime_ms + wireless_config::command_timeout_ms};
    command_at = now;
    reset = Reset::Pending;
    return true;
  }

  // EFFECTS: Expire unanswered requests, or return the same command for retry.
  bool pending_command(uint32_t now, telemetry::Command &result) {
    if (now - command_at >= wireless_config::command_timeout_ms) {
      reset = Reset::Idle;
    }
    if (reset != Reset::Pending) { return false; }
    result = command;
    return true;
  }

 private:
  telemetry::Status status;
  telemetry::Command command;
  enum class Reset { Idle, Pending, Rebooting };
  Reset reset = Reset::Idle;
  uint32_t received_at = 0, command_at = 0;
};

WiFiServer server(wireless_config::port);
WiFiClient client;
ServerState state;
bool debug_mode = false;
uint32_t server_boot = 0;
uint32_t last_display = 0, last_retry = 0;

void read_commands() {
  // d and D change this display. r and R need a reply from the sensor.
  static uint32_t next_id = 0;
  while (Serial.available() > 0) {
    const char key = static_cast<char>(Serial.read());
    const uint32_t now = millis();
    if (key == 'd' || key == 'D') {
      debug_mode = key == 'd';
      last_display = now - wireless_config::send_ms;
    } else if (telemetry::valid_action(key)) {
      if (client.connected() && state.request(key, server_boot, ++next_id, now)) {
        last_retry = now - wireless_config::send_ms;
      } else if (debug_mode) {
        Serial.println("[command] Sensor offline or another reset is pending.");
      }
    }
  }
}

void receive_status() {
  /*
   * A line can arrive over several calls to loop(). Keep the partial line
   * until we see a newline or a new client connects.
   */
  static telemetry::LineBuffer input;
  static uint32_t connected_at = 0;
  if (!client.connected()) {
    client.stop();
    client = server.accept();
    input.reset();
    connected_at = millis();
    if (client) { client.setNoDelay(true); }
  }
  // Leave time for serial input and the display even if data keeps arriving.
  const unsigned int limit = telemetry::line_capacity * 2;
  for (unsigned int i = 0; i < limit && client.available(); ++i) {
    if (!input.push(static_cast<char>(client.read()))) { continue; }
    telemetry::Status status;
    if (telemetry::parse_status(input.line(), status)) { state.accept(status, millis()); }
  }
  // Give a new client time to send its first update, then close a silent connection.
  const uint32_t now = millis();
  if (client.connected() && now - connected_at > wireless_config::stale_ms && !state.online(now)) {
    client.stop();
    input.reset();
  }
}

void send_command() {
  const uint32_t now = millis();
  telemetry::Command command;
  if (!state.pending_command(now, command) || !client.connected() ||
      now - last_retry < wireless_config::send_ms) { return; }
  char line[96];
  const unsigned int size = telemetry::format_command(command, line, sizeof(line));
  if (size == 0 || client.print(line) != size) { client.stop(); }
  last_retry = now;
}

void report_status() {
  const uint32_t now = millis();
  if (now - last_display < wireless_config::send_ms) { return; }
  last_display = now;
  char text[telemetry::line_capacity];
  if (!debug_mode) {
    telemetry::format_counts(state.latest(), state.counts_available(now), text, sizeof(text));
    Serial.print(text);
  } else if (state.online(now)) {
    telemetry::format_debug(state.latest(), text, sizeof(text));
    Serial.print(text);
    Serial.print("\n");
  } else {
    Serial.println("[wireless] Sensor offline; waiting for fresh telemetry.");
  }
}

void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  server_boot = esp_random();
  if (server_boot == 0) { server_boot = 1; }
  WiFi.mode(WIFI_AP);
  const IPAddress address(wireless_config::server_ip);
  if (!WiFi.softAPConfig(address, address, IPAddress(255, 255, 255, 0)) ||
      !WiFi.softAP(wireless_config::ssid, wireless_config::password, 1, false, 1)) {
    Serial.println("[error] Could not start the server Wi-Fi network.");
    return;
  }
  server.begin();
}

void loop() {
  // Read replies first so a reset that just succeeded will not be sent again.
  receive_status();
  read_commands();
  send_command();
  report_status();
  delay(1);
}
