#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

struct HeelContactOutput {
  float heel_force_N = 0.0f;
  bool heel_contact = false;
};

HeelContactOutput updateHeelContact(int heel_force_raw_adc, const RuntimeParameters& parameters);

}  // namespace exo
