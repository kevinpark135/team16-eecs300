#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>

// Shared Wi-Fi settings and message definitions for the two sketches.
namespace wireless_config {
// Both boards use this local network; no external router is needed.
constexpr char SSID[] = "team16";
constexpr char PASSWORD[] = "team16final";
constexpr std::uint16_t PORT = 80;
constexpr std::uint32_t SEND_MS = 500;
constexpr std::uint32_t STALE_MS = 2500;
constexpr std::uint32_t COMMAND_TIMEOUT_MS = 5000;
}

namespace telemetry {
constexpr unsigned int LINE_CAPACITY = 512;

struct Status {
  std::uint32_t boot = 0, sequence = 0, uptimeMs = 0;
  std::uint32_t in = 0, out = 0;
  int occupancy = 0;
  int centroid = -1, thermal = -1;
  std::uint32_t pending = 0, rejected = 0, lidarFrames = 0, lidarErrors = 0;
  int thermalError = 0;
  bool ready = false, calibrated = false, lidarFresh = false;
  std::uint32_t thermalStatus = 0;
  std::uint32_t commandServer = 0, commandId = 0;
  char appliedCommand = '-';
  int setupError = 0, rssi = 0;
};

struct Command {
  std::uint32_t server = 0, id = 0, targetBoot = 0;
  char action = '-';
  std::uint32_t expiresAt = 0; // Uses the target sensor's uptime, not the server clock.
};

inline bool validAction(char action) { return action == 'r' || action == 'R'; }

// TCP can split a line across reads, or deliver several lines at once.
class LineBuffer {
 public:
  bool push(char c) {
    if (c == '\n') {
      data[used] = '\0';
      const bool complete = !overflow && used != 0;
      used = 0;
      overflow = false;
      return complete;
    }
    if (c == '\r') { return false; }
    if (c == '\0' || used + 1 >= LINE_CAPACITY) { overflow = true; }
    if (!overflow) { data[used++] = c; }
    return false;
  }
  const char *line() const { return data; }
  void reset() { used = 0; overflow = false; }
 private:
  char data[LINE_CAPACITY] = {};
  unsigned int used = 0;
  bool overflow = false;
};

// Strict decimal fields: reject missing fields, overflow, and trailing data.
class Reader {
 public:
  explicit Reader(const char *line) : cursor(line) {}
  bool prefix(const char *text) {
    const unsigned int size = std::strlen(text);
    if (std::strncmp(cursor, text, size) != 0) { return false; }
    cursor += size;
    return true;
  }
  bool number(std::uint32_t &value) {
    if (*cursor < '0' || *cursor > '9') { return false; }
    std::uint32_t result = 0;
    while (*cursor >= '0' && *cursor <= '9') {
      const unsigned int digit = *cursor++ - '0';
      if (result > (UINT32_MAX - digit) / 10) { return false; }
      result = result * 10 + digit;
    }
    value = result;
    return separator();
  }
  bool number(int &value) {
    const bool negative = *cursor == '-';
    if (negative) { ++cursor; }
    std::uint32_t magnitude = 0;
    if (!number(magnitude)) { return false; }
    const std::uint32_t limit = negative ? 2147483648u : 2147483647u;
    if (magnitude > limit) { return false; }
    value = negative ? static_cast<int>(-static_cast<std::int64_t>(magnitude))
                     : static_cast<int>(magnitude);
    return true;
  }
  bool flag(bool &value) {
    std::uint32_t numberValue = 0;
    if (!number(numberValue) || numberValue > 1) { return false; }
    value = numberValue != 0;
    return true;
  }
  bool action(char &value) {
    value = *cursor;
    if (value == '\0') { return false; }
    ++cursor;
    return separator();
  }
  bool end() const { return *cursor == '\0' && !trailingComma; }
 private:
  bool separator() {
    trailingComma = *cursor == ',';
    if (trailingComma) { ++cursor; return true; }
    return *cursor == '\0';
  }
  const char *cursor;
  bool trailingComma = false;
};

inline unsigned int formatStatus(const Status &s, char *line, unsigned int capacity) {
  const int size = std::snprintf(line, capacity,
      "STATE,1,%lu,%lu,%lu,%lu,%lu,%ld,%d,%d,%lu,%lu,%lu,%lu,%d,%u,%u,%u,%u,%lu,%lu,%c,%d,%d\n",
      static_cast<unsigned long>(s.boot), static_cast<unsigned long>(s.sequence),
      static_cast<unsigned long>(s.uptimeMs), static_cast<unsigned long>(s.in),
      static_cast<unsigned long>(s.out), static_cast<long>(s.occupancy), s.centroid, s.thermal,
      static_cast<unsigned long>(s.pending), static_cast<unsigned long>(s.rejected),
      static_cast<unsigned long>(s.lidarFrames), static_cast<unsigned long>(s.lidarErrors),
      s.thermalError, unsigned(s.ready), unsigned(s.calibrated), unsigned(s.lidarFresh),
      unsigned(s.thermalStatus), static_cast<unsigned long>(s.commandServer),
      static_cast<unsigned long>(s.commandId), s.appliedCommand, s.setupError, s.rssi);
  return size > 0 && static_cast<unsigned int>(size) < capacity ? size : 0;
}

inline bool parseStatus(const char *line, Status &result) {
  Reader reader(line);
  Status s;
  if (!reader.prefix("STATE,1,") || !reader.number(s.boot) || !reader.number(s.sequence) ||
      !reader.number(s.uptimeMs) || !reader.number(s.in) || !reader.number(s.out) ||
      !reader.number(s.occupancy) || !reader.number(s.centroid) || !reader.number(s.thermal) ||
      !reader.number(s.pending) || !reader.number(s.rejected) || !reader.number(s.lidarFrames) ||
      !reader.number(s.lidarErrors) || !reader.number(s.thermalError) || !reader.flag(s.ready) ||
      !reader.flag(s.calibrated) || !reader.flag(s.lidarFresh) || !reader.number(s.thermalStatus) ||
      !reader.number(s.commandServer) || !reader.number(s.commandId) ||
      !reader.action(s.appliedCommand) || !reader.number(s.setupError) ||
      !reader.number(s.rssi) || !reader.end()) { return false; }
  if (s.boot == 0 || s.centroid < -1 || s.centroid > 128 || s.thermal < -1 || s.thermal > 768 ||
      s.pending > 8 || s.thermalStatus > 5 ||
      (s.appliedCommand != '-' && !validAction(s.appliedCommand))) { return false; }
  result = s;
  return true;
}

inline unsigned int formatCommand(const Command &c, char *line, unsigned int capacity) {
  const int size = std::snprintf(line, capacity, "CMD,1,%lu,%lu,%lu,%c,%lu\n",
      static_cast<unsigned long>(c.server), static_cast<unsigned long>(c.id),
      static_cast<unsigned long>(c.targetBoot), c.action, static_cast<unsigned long>(c.expiresAt));
  return size > 0 && static_cast<unsigned int>(size) < capacity ? size : 0;
}

inline bool parseCommand(const char *line, Command &result) {
  Reader reader(line);
  Command c;
  if (!reader.prefix("CMD,1,") || !reader.number(c.server) || !reader.number(c.id) ||
      !reader.number(c.targetBoot) || !reader.action(c.action) || !reader.number(c.expiresAt) || !reader.end() ||
      c.server == 0 || c.id == 0 || c.targetBoot == 0 || !validAction(c.action)) { return false; }
  result = c;
  return true;
}

class CommandGuard {
 public:
  bool accept(const Command &c, std::uint32_t boot, std::uint32_t now) {
    if (!validAction(c.action) || c.targetBoot != boot || c.server == 0 || c.id == 0) { return false; }
    if (static_cast<std::int32_t>(now - c.expiresAt) >= 0) { return false; }
    if (c.server == last.server && static_cast<std::int32_t>(c.id - last.id) <= 0) { return false; }
    last = c;
    return true;
  }
  Command last;
};

inline const char *thermalName(unsigned int status) {
  const char *names[] = {"WAITING", "CALIBRATING", "READY", "DEGRADED", "INVALID", "STALE"};
  return status < 6 ? names[status] : "INVALID";
}

inline const char *systemName(const Status &s) {
  if (!s.ready) { return s.setupError == 0 ? "BOOTING" : "SENSOR_ERROR"; }
  if (!s.calibrated || s.thermalStatus < 2) { return "CALIBRATING"; }
  if (!s.lidarFresh) { return "LIDAR_STALE"; }
  if (s.thermal < 0) { return "THERMAL_UNAVAILABLE"; }
  return "READY";
}

// Used by both boards so debug mode preserves the integrated status text.
inline void formatDebug(const Status &s, char *text, unsigned int capacity) {
  if (!s.calibrated) {
    std::snprintf(text, capacity, "[calibration] LiDAR frames=%lu errors=%lu thermal=%s\r\n",
        static_cast<unsigned long>(s.lidarFrames), static_cast<unsigned long>(s.lidarErrors),
        thermalName(s.thermalStatus));
    return;
  }
  char centroid[16], thermal[16], error[48] = {};
  if (s.centroid >= 0) { std::snprintf(centroid, sizeof(centroid), "%d", s.centroid); }
  else { std::strcpy(centroid, "--"); }
  if (s.thermal >= 0) { std::snprintf(thermal, sizeof(thermal), "%d", s.thermal); }
  else { std::strcpy(thermal, "--"); }
  if (s.thermalError != 0) { std::snprintf(error, sizeof(error), "    thermalError=%d", s.thermalError); }
  std::snprintf(text, capacity,
      "RUNNING COUNT | IN: %-10luOUT: %-10luCENTROID: %-10sOCCUPANCY: %-10ldTHERMAL: %s"
      "    PENDING: %lu    REJECTED: %lu%s\r\n",
      static_cast<unsigned long>(s.in), static_cast<unsigned long>(s.out), centroid,
      static_cast<long>(s.occupancy), thermal, static_cast<unsigned long>(s.pending),
      static_cast<unsigned long>(s.rejected), error);
}

inline void formatCounts(const Status &s, bool online, char *text, unsigned int capacity) {
  if (!online) {
    std::snprintf(text, capacity, "IN: --    OUT: --    OCCUPANCY: --\n\n");
    return;
  }
  std::snprintf(text, capacity, "IN: %lu    OUT: %lu    OCCUPANCY: %ld\n\n",
      static_cast<unsigned long>(s.in), static_cast<unsigned long>(s.out), static_cast<long>(s.occupancy));
}
}
