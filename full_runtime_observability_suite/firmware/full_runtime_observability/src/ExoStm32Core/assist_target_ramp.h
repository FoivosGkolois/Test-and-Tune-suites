#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

void resetAssistTargetRampState();
CommandRequest applyAssistTargetRamp(const CommandRequest& raw_request,
                                     const RuntimeParameters& parameters,
                                     uint32_t timestamp_us);

}  // namespace exo
