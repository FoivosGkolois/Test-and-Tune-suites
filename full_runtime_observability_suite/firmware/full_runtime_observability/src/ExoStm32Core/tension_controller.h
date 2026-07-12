#pragma once

#include <Arduino.h>

#include "cable_force.h"
#include "types.h"

namespace exo {

void resetTensionControllerState();
float computeTensionRequestedEffort(const CommandRequest& command,
                                    const CableForceOutput& cable,
                                    const RuntimeParameters& parameters,
                                    uint32_t timestamp_us,
                                    bool previous_effort_was_limited);

}  // namespace exo
