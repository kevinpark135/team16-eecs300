#pragma once

// Default to blob counts at 115200 baud. Enable diagnostics for sensor details,
// or disable both text modes for the SDL viewer's binary stream.
#ifndef THERMAL_DIAGNOSTIC_MODE
#define THERMAL_DIAGNOSTIC_MODE 0
#endif

#ifndef THERMAL_BLOB_COUNT_MODE
#define THERMAL_BLOB_COUNT_MODE (!THERMAL_DIAGNOSTIC_MODE)
#endif

#if THERMAL_DIAGNOSTIC_MODE != 0 && THERMAL_DIAGNOSTIC_MODE != 1
#error "THERMAL_DIAGNOSTIC_MODE must be 0 or 1"
#endif

#if THERMAL_DIAGNOSTIC_MODE && THERMAL_BLOB_COUNT_MODE
#error "Choose either diagnostics or blob counts"
#endif
