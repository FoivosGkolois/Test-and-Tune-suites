#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

void initializeMotorDriver();
void disableMotorOutput();
MotorDriverOutput updateMotorDriverTarget(float safe_effort_cmd,
                                          bool motor_driver_enable_request,
                                          const RuntimeParameters& parameters);
void serviceMotorDriverFast();
MotorDriverOutput getLastMotorDriverOutput();

}  // namespace exo
