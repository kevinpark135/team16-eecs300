#include <Arduino.h>
#include <WiFi.h>
#include <esp_system.h>
#include "../integrated/sharedVariable.h"

// Only the server loop owns this state; receiving a duplicate never adds counts.
class ServerState {
 public:
  telemetry::Status latest;
  telemetry::Command command;
  bool seen = false, pending = false;
  bool awaitingReboot = false;
  std::uint32_t receivedAt = 0, commandAt = 0;

  bool accept(const telemetry::Status &status, std::uint32_t now) {
    if (seen && status.boot == latest.boot &&
        static_cast<std::int32_t>(status.sequence - latest.sequence) <= 0) { return false; }
    // A reboot completes R, but must never replay an old r against the new boot.
    if (seen && status.boot != latest.boot) { pending = false; awaitingReboot = false; }
    latest = status;
    receivedAt = now;
    seen = true;
    if (pending && status.commandServer == command.server && status.commandId == command.id &&
        status.appliedCommand == command.action) {
      pending = false;
      awaitingReboot = command.action == 'R';
    }
    return true;
  }

  bool online(std::uint32_t now) const {
    return seen && now - receivedAt <= wireless_config::STALE_MS;
  }
  bool countsAvailable(std::uint32_t now) const { return online(now) && !awaitingReboot; }

  bool request(char action, std::uint32_t server, std::uint32_t id, std::uint32_t now) {
    if (!telemetry::validAction(action) || !online(now) || pending || awaitingReboot) { return false; }
    command = {server, id, latest.boot, action, latest.uptimeMs + wireless_config::COMMAND_TIMEOUT_MS};
    commandAt = now;
    pending = true;
    return true;
  }

  void expire(std::uint32_t now) {
    if (now - commandAt >= wireless_config::COMMAND_TIMEOUT_MS) {
      pending = false;
      awaitingReboot = false;
    }
  }
};

WiFiServer server(wireless_config::PORT);
WiFiClient sensorClient;
telemetry::LineBuffer input;
ServerState state;
bool debugMode = false;
std::uint32_t serverBoot = 0, nextCommandId = 0;
std::uint32_t connectedAt = 0, lastDisplay = 0, lastCommandSend = 0;

void readCommands()
{
  while (Serial.available() > 0)
  {
    const char command = static_cast<char>(Serial.read());
    if (command == 'd') { debugMode = true; lastDisplay = millis() - wireless_config::SEND_MS; }
    else if (command == 'D') { debugMode = false; lastDisplay = millis() - wireless_config::SEND_MS; }
    else if (command == 'r' || command == 'R')
    {
      if (sensorClient.connected() && state.request(command, serverBoot, ++nextCommandId, millis()))
      {
        lastCommandSend = millis() - wireless_config::SEND_MS;
      }
      else if (debugMode) { Serial.println("[command] Sensor offline or another reset is pending."); }
    }
  }
}

void receiveStatus()
{
  if (!sensorClient.connected())
  {
    sensorClient.stop();
    sensorClient = server.accept();
    input.reset();
    connectedAt = millis();
    if (sensorClient) { sensorClient.setNoDelay(true); }
  }
  for (unsigned int bytes = 0; bytes < telemetry::LINE_CAPACITY * 2 && sensorClient.available(); ++bytes)
  {
    if (!input.push(static_cast<char>(sensorClient.read()))) { continue; }
    telemetry::Status status;
    if (telemetry::parseStatus(input.line(), status)) { state.accept(status, millis()); }
  }
  // A silent or malformed connection must not prevent a later reconnect.
  const std::uint32_t now = millis();
  if (sensorClient.connected() && now - connectedAt > wireless_config::STALE_MS && !state.online(now))
  {
    sensorClient.stop();
    input.reset();
  }
}

void sendCommand()
{
  const std::uint32_t now = millis();
  state.expire(now);
  if (!state.pending || !sensorClient.connected() || now - lastCommandSend < wireless_config::SEND_MS) { return; }
  char line[96];
  const unsigned int size = telemetry::formatCommand(state.command, line, sizeof(line));
  if (size == 0 || sensorClient.write(reinterpret_cast<const uint8_t *>(line), size) != size) { sensorClient.stop(); }
  lastCommandSend = now;
}

void reportStatus()
{
  const std::uint32_t now = millis();
  if (now - lastDisplay < wireless_config::SEND_MS) { return; }
  lastDisplay = now;
  char text[telemetry::LINE_CAPACITY];
  if (!debugMode)
  {
    telemetry::formatCounts(state.latest, state.countsAvailable(now), text, sizeof(text));
    Serial.print(text);
    return;
  }
  if (!state.online(now))
  {
    Serial.println("[wireless] Sensor offline; waiting for fresh telemetry.");
    return;
  }
  telemetry::formatDebug(state.latest, text, sizeof(text));
  Serial.print(text);
  Serial.print("\n");
}

void setup()
{
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);
  serverBoot = esp_random();
  if (serverBoot == 0) { serverBoot = 1; }
  WiFi.mode(WIFI_AP);
  const IPAddress address(192, 168, 4, 1);
  if (!WiFi.softAPConfig(address, address, IPAddress(255, 255, 255, 0)) ||
      !WiFi.softAP(wireless_config::SSID, wireless_config::PASSWORD, 1, false, 1))
  {
    Serial.println("[error] Could not start the server Wi-Fi network.");
    return;
  }
  server.begin();
}

void loop()
{
  receiveStatus();
  readCommands();
  sendCommand();
  reportStatus();
  delay(1);
}
