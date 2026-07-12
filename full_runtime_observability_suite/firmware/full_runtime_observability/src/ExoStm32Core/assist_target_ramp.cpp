#include "assist_target_ramp.h"

#include <math.h>

#include "config.h"

namespace exo {
namespace {

float current_target_force_N = 0.0f;
uint32_t previous_timestamp_us = 0;
bool initialized = false;

float clampFloat(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

float validDtSeconds(uint32_t timestamp_us) {
  if (previous_timestamp_us == 0) {
    previous_timestamp_us = timestamp_us;
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }

  const float dt_s = static_cast<float>(static_cast<uint32_t>(timestamp_us - previous_timestamp_us)) /
                     1000000.0f;
  previous_timestamp_us = timestamp_us;

  if (dt_s < MIN_VALID_DT_S || dt_s > MAX_VALID_DT_S) {
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }
  return dt_s;
}

float sanitizedRate(float rate_N_per_s) {
  if (!isfinite(rate_N_per_s) || rate_N_per_s < 0.0f) {
    return 0.0f;
  }
  return rate_N_per_s;
}

float targetForMode(const CommandRequest& raw_request, const RuntimeParameters& parameters) {
  if (raw_request.mode == ControlMode::ASSIST && raw_request.motor_enable_request) {
    return raw_request.target_force_N;
  }
  return parameters.transparency_min_tension_N;
}

}  // namespace

void resetAssistTargetRampState() {
  current_target_force_N = 0.0f;
  previous_timestamp_us = 0;
  initialized = false;
}

CommandRequest applyAssistTargetRamp(const CommandRequest& raw_request,
                                     const RuntimeParameters& parameters,
                                     uint32_t timestamp_us) {
  CommandRequest ramped_request = raw_request;

  const float final_target_force_N = targetForMode(raw_request, parameters);
  if (!initialized) {
    current_target_force_N = parameters.transparency_min_tension_N;
    previous_timestamp_us = timestamp_us;
    initialized = true;
  }

  const float dt_s = validDtSeconds(timestamp_us);
  float delta_N = final_target_force_N - current_target_force_N;

  if (delta_N > 0.0f) {
    const float ramp_up_N_per_s = sanitizedRate(parameters.assist_ramp.ramp_up_N_per_s);
    if (ramp_up_N_per_s <= 0.0f) {
      current_target_force_N = final_target_force_N;
    } else {
      current_target_force_N += clampFloat(delta_N, 0.0f, ramp_up_N_per_s * dt_s);
    }
  } else if (delta_N < 0.0f) {
    const float ramp_down_N_per_s = sanitizedRate(parameters.assist_ramp.ramp_down_N_per_s);
    if (ramp_down_N_per_s <= 0.0f) {
      current_target_force_N = final_target_force_N;
    } else {
      current_target_force_N += clampFloat(delta_N, -ramp_down_N_per_s * dt_s, 0.0f);
    }
  }

  ramped_request.target_force_N = current_target_force_N;
  return ramped_request;
}

}  // namespace exo
