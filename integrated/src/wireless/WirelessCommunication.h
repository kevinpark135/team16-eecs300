#ifndef TEAM16_EECS300_INTEGRATED_SRC_WIRELESS_WIRELESSCOMMUNICATION_H
#define TEAM16_EECS300_INTEGRATED_SRC_WIRELESS_WIRELESSCOMMUNICATION_H

#include <stdint.h>
#include <cstdio>
#include <cstring>

// Shared Wi-Fi settings and message definitions for the two sketches.
namespace wireless_config {
// Both boards use the server's local network.
constexpr uint8_t server_ip[] = {192, 168, 4, 1};
constexpr char ssid[] = "team16";
constexpr char password[] = "team16final";
constexpr uint16_t port = 80;
constexpr uint32_t send_ms = 500;
constexpr uint32_t stale_ms = 2500;
constexpr uint32_t command_timeout_ms = 5000;
}

namespace telemetry {
using namespace std;

/*
 * Both sketches use this file. Each message is one line of text.
 * STATE carries totals to the display. CMD carries a reset back to the sensor.
 */
constexpr unsigned int line_capacity = 512;

/*
 * Each status includes the current totals. If the server misses an update,
 * it can catch up when the next one arrives.
 */
struct Status {
  // boot changes on restart. sequence increases with each new status.
  uint32_t boot = 0, sequence = 0, uptime_ms = 0;
  uint32_t in = 0, out = 0;
  int occupancy = 0;
  int centroid = -1, thermal = -1;
  uint32_t pending = 0, rejected = 0, lidar_frames = 0, lidar_errors = 0;
  int thermal_error = 0;
  bool ready = false, calibrated = false, lidar_fresh = false;
  uint32_t thermal_status = 0;
  // Echo the last reset so the server knows when to stop sending it.
  uint32_t command_server = 0, command_id = 0;
  char last_action = '-';
  int setup_error = 0, rssi = 0;
};

struct Command {
  /*
   * The server keeps the same ID on retries. target_boot prevents an old
   * command from resetting a sensor that has already restarted.
   */
  uint32_t server = 0, id = 0, target_boot = 0;
  char action = '-';
  uint32_t expires_at = 0; // Uses the target sensor's uptime, not the server clock.
};

inline bool valid_action(char action) { return action == 'r' || action == 'R'; }

// TCP can split a line across reads, or deliver several lines at once.
class LineBuffer {
 public:
  /*
   * Feed in one character at a time. When push returns true, read line()
   * before the next character starts overwriting the buffer.
   */
  bool push(char c) {
    if (c == '\n') {
      data[used] = '\0';
      const bool complete = !overflow && used != 0;
      reset();
      return complete;
    }
    if (c == '\r') { return false; }
    if (c == '\0' || used + 1 >= line_capacity) { overflow = true; }
    if (!overflow) { data[used++] = c; }
    return false;
  }
  const char *line() const { return data; }
  void reset() { used = 0; overflow = false; }
 private:
  char data[line_capacity] = {};
  unsigned int used = 0;
  bool overflow = false;
};

/*
 * Read the comma-separated fields from left to right. cursor points to
 * the next character to read. A bad field makes the whole message fail.
 */
class Reader {
 public:
  explicit Reader(const char *line) : cursor(line) {}
  bool prefix(const char *text) {
    const unsigned int size = strlen(text);
    if (strncmp(cursor, text, size) != 0) { return false; }
    cursor += size;
    return true;
  }
  bool number(uint32_t &value) {
    if (*cursor < '0' || *cursor > '9') { return false; }
    uint32_t result = 0;
    while (*cursor >= '0' && *cursor <= '9') {
      const unsigned int digit = *cursor - '0';
      ++cursor;
      // Check that the next digit will fit before multiplying by ten.
      if (result > (UINT32_MAX - digit) / 10) { return false; }
      result = result * 10 + digit;
    }
    value = result;
    return separator();
  }
  bool number(int &value) {
    const bool negative = *cursor == '-';
    if (negative) { ++cursor; }
    uint32_t magnitude = 0;
    if (!number(magnitude)) { return false; }
    int64_t signed_value = magnitude;
    if (negative) { signed_value = -signed_value; }
    if (signed_value < INT32_MIN || signed_value > INT32_MAX) { return false; }
    value = static_cast<int>(signed_value);
    return true;
  }
  bool flag(bool &value) {
    uint32_t raw = 0;
    if (!number(raw) || raw > 1) { return false; }
    value = raw != 0;
    return true;
  }
  bool action(char &value) {
    value = *cursor;
    if (value == '\0') { return false; }
    ++cursor;
    return separator();
  }
  bool end() const { return *cursor == '\0'; }
 private:
  bool separator() {
    if (end()) { return true; }
    if (*cursor != ',') { return false; }
    ++cursor;
    return !end(); // A trailing comma would start an empty field.
  }
  const char *cursor;
};

/*
 * REQUIRES: line has room for capacity bytes, including the terminator.
 * EFFECTS: Write one newline-terminated message. Return zero if it does not fit.
 */
inline unsigned int format_status(const Status &s, char *line, unsigned int capacity) {
  const int size = snprintf(line, capacity,
      "STATE,1,%lu,%lu,%lu,%lu,%lu,%d,%d,%d,%lu,%lu,%lu,%lu,%d,%d,%d,%d,%lu,%lu,%lu,%c,%d,%d\n",
      static_cast<unsigned long>(s.boot), static_cast<unsigned long>(s.sequence),
      static_cast<unsigned long>(s.uptime_ms), static_cast<unsigned long>(s.in),
      static_cast<unsigned long>(s.out), s.occupancy, s.centroid, s.thermal,
      static_cast<unsigned long>(s.pending), static_cast<unsigned long>(s.rejected),
      static_cast<unsigned long>(s.lidar_frames), static_cast<unsigned long>(s.lidar_errors),
      s.thermal_error, s.ready, s.calibrated, s.lidar_fresh,
      static_cast<unsigned long>(s.thermal_status), static_cast<unsigned long>(s.command_server),
      static_cast<unsigned long>(s.command_id), s.last_action, s.setup_error, s.rssi);
  return size > 0 && static_cast<unsigned int>(size) < capacity ? size : 0;
}

inline bool parse_status(const char *line, Status &result) {
  Reader reader(line);
  Status s;
  /*
   * Keep this order in sync with format_status. Copy into result only
   * after every field passes its checks.
   */
  if (!reader.prefix("STATE,1,") || !reader.number(s.boot) ||
      !reader.number(s.sequence) || !reader.number(s.uptime_ms)) { return false; }
  if (!reader.number(s.in) || !reader.number(s.out) || !reader.number(s.occupancy) ||
      !reader.number(s.centroid) || !reader.number(s.thermal) ||
      !reader.number(s.pending) || !reader.number(s.rejected)) { return false; }
  if (!reader.number(s.lidar_frames) || !reader.number(s.lidar_errors) ||
      !reader.number(s.thermal_error) || !reader.flag(s.ready) || !reader.flag(s.calibrated) ||
      !reader.flag(s.lidar_fresh) || !reader.number(s.thermal_status)) { return false; }
  if (!reader.number(s.command_server) || !reader.number(s.command_id) ||
      !reader.action(s.last_action) || !reader.number(s.setup_error) ||
      !reader.number(s.rssi) || !reader.end()) { return false; }
  if (s.boot == 0 || s.centroid < -1 || s.centroid > 128 || s.thermal < -1 || s.thermal > 768 ||
      s.pending > 8 || s.thermal_status > 5 ||
      (s.last_action != '-' && !valid_action(s.last_action))) { return false; }
  result = s;
  return true;
}

inline unsigned int format_command(const Command &c, char *line, unsigned int capacity) {
  const int size = snprintf(line, capacity, "CMD,1,%lu,%lu,%lu,%c,%lu\n",
      static_cast<unsigned long>(c.server), static_cast<unsigned long>(c.id),
      static_cast<unsigned long>(c.target_boot), c.action, static_cast<unsigned long>(c.expires_at));
  return size > 0 && static_cast<unsigned int>(size) < capacity ? size : 0;
}

inline bool valid_command(const Command &c) {
  return c.server != 0 && c.id != 0 && c.target_boot != 0 && valid_action(c.action);
}

inline bool parse_command(const char *line, Command &result) {
  Reader reader(line);
  Command c;
  if (!reader.prefix("CMD,1,") || !reader.number(c.server) || !reader.number(c.id) ||
      !reader.number(c.target_boot) || !reader.action(c.action) ||
      !reader.number(c.expires_at) || !reader.end()) { return false; }
  if (!valid_command(c)) { return false; }
  result = c;
  return true;
}

/*
 * MODIFIES: The acknowledgement fields in status for an accepted reset.
 * EFFECTS: Accept each fresh reset once, even if the server retries it.
 */
inline bool accept_command(const Command &cmd, Status &status, uint32_t now) {
  if (!valid_command(cmd) || cmd.target_boot != status.boot) { return false; }
  // Signed differences keep the comparison valid when millis() wraps.
  if (static_cast<int32_t>(now - cmd.expires_at) >= 0) { return false; }
  if (cmd.server == status.command_server &&
      static_cast<int32_t>(cmd.id - status.command_id) <= 0) { return false; }
  status.command_server = cmd.server;
  status.command_id = cmd.id;
  status.last_action = cmd.action;
  return true;
}

inline const char *thermal_name(unsigned int status) {
  const char *names[] = {"WAITING", "CALIBRATING", "READY", "DEGRADED", "INVALID", "STALE"};
  return status < 6 ? names[status] : "INVALID";
}

// Used by both boards so debug mode preserves the integrated status text.
inline void format_debug(const Status &s, char *text, unsigned int capacity) {
  if (!s.calibrated) {
    snprintf(text, capacity, "[calibration] LiDAR frames=%lu errors=%lu thermal=%s\r\n",
        static_cast<unsigned long>(s.lidar_frames), static_cast<unsigned long>(s.lidar_errors),
        thermal_name(s.thermal_status));
    return;
  }
  char centroid[16] = "--", thermal[16] = "--", error[48] = {};
  if (s.centroid >= 0) { snprintf(centroid, sizeof(centroid), "%d", s.centroid); }
  if (s.thermal >= 0) { snprintf(thermal, sizeof(thermal), "%d", s.thermal); }
  if (s.thermal_error != 0) { snprintf(error, sizeof(error), "    thermalError=%d", s.thermal_error); }
  snprintf(text, capacity,
      "RUNNING COUNT | IN: %-10luOUT: %-10luCENTROID: %-10sOCCUPANCY: %-10dTHERMAL: %s"
      "    PENDING: %lu    REJECTED: %lu%s\r\n",
      static_cast<unsigned long>(s.in), static_cast<unsigned long>(s.out), centroid,
      s.occupancy, thermal, static_cast<unsigned long>(s.pending),
      static_cast<unsigned long>(s.rejected), error);
}

inline void format_counts(const Status &s, bool online, char *text, unsigned int capacity) {
  if (!online) {
    snprintf(text, capacity, "IN: --    OUT: --    OCCUPANCY: --\n\n");
    return;
  }
  snprintf(text, capacity, "IN: %lu    OUT: %lu    OCCUPANCY: %d\n\n",
      static_cast<unsigned long>(s.in), static_cast<unsigned long>(s.out), s.occupancy);
}
} // namespace telemetry

// EFFECTS: Start the Wi-Fi task. Return false if queue or task creation fails.
bool init_wifi_task(uint32_t boot);
// Copy the latest sensor results for the Wi-Fi task without waiting for the network.
void update_shared_status(const telemetry::Status &status);
// Take one server command; the sensor loop applies it.
bool read_server_command(telemetry::Command &command);

#endif // TEAM16_EECS300_INTEGRATED_SRC_WIRELESS_WIRELESSCOMMUNICATION_H
