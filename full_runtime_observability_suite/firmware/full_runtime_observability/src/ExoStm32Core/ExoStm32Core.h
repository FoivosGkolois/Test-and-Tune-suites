#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

// Shared STM32 firmware core.
// The core remains hardware-facing and deterministic; the active sketch/wrapper
// provides the communication stream.
void initializeFirmwareCore(Stream& comms);
void initializeFirmwareCore(Stream& comms, FirmwareProfile profile);

// Compatibility overloads kept for older wrappers/tests. The current Mode 1
// wrappers call the simpler always-streaming API below.
void initializeFirmwareCore(Stream& comms, FirmwareProfile profile, bool telemetry_enabled);
void updateFirmwareCore(Stream& comms);
void updateFirmwareCore(Stream& comms, bool telemetry_enabled);

}  // namespace exo
