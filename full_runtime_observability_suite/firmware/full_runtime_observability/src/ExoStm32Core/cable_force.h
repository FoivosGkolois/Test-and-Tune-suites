#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

struct CableForceOutput {
  float cable_force_N = 0.0f;
  bool force_valid = false;

  // Signed distance from the acceptable cable-tension band.
  //   < 0: slack amount in N below cable_slack_threshold_N
  //   = 0: inside the acceptable tension band
  //   > 0: overtension amount in N above cable_overtension_limit_N
  float cable_tension_limit_error_N = 0.0f;
};

bool estimateFsrForceN(int raw_adc, const RuntimeParameters& parameters, float& force_N);
CableForceOutput updateCableForce(int cable_force_raw_adc, const RuntimeParameters& parameters);

}  // namespace exo
