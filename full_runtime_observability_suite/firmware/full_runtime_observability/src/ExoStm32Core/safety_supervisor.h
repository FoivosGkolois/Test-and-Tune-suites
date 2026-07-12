#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

EffortLimitResult limitEffortBySafety(const SafetyLimiterInput& input);

}  // namespace exo
