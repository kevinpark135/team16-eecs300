#pragma once

#include "sharedVariable.h"

// Start Wi-Fi on a separate task, as in Lab 07.
bool init_wifi_task(std::uint32_t boot);
// Copy the latest sensor results for the Wi-Fi task without waiting for the network.
void update_shared_status(const telemetry::Status &status);
// Take one server command; the sensor loop applies it.
bool read_server_command(telemetry::Command &command);
