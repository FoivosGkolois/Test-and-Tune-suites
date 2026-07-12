#include "tension_controller.h"

#include <math.h>

#include "config.h"

namespace exo {
namespace {

float integral_effort = 0.0f;
uint32_t previous_timestamp_us = 0;
float previous_cable_force_N = 0.0f;
bool previous_cable_force_valid = false;
ControlMode previous_control_mode = ControlMode::IDLE;
bool previous_control_mode_initialized = false;

float clampFloat(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

float validDtSeconds(uint32_t timestamp_us, bool& valid_dt) {
  valid_dt = true;
  if (previous_timestamp_us == 0) {
    previous_timestamp_us = timestamp_us;
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }

  const float dt_s = static_cast<float>(static_cast<uint32_t>(timestamp_us - previous_timestamp_us)) /
                     1000000.0f;
  previous_timestamp_us = timestamp_us;

  if (dt_s < MIN_VALID_DT_S || dt_s > MAX_VALID_DT_S) {
    valid_dt = false;
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }
  return dt_s;
}

void resetPiState() {
  integral_effort = 0.0f;
  previous_timestamp_us = 0;
  previous_cable_force_N = 0.0f;
  previous_cable_force_valid = false;
  previous_control_mode = ControlMode::IDLE;
  previous_control_mode_initialized = false;
}

void resetStoredControllerTerms() {
  integral_effort = 0.0f;
  previous_cable_force_N = 0.0f;
  previous_cable_force_valid = false;
}

void resetIntegralOnModeChange(ControlMode current_mode) {
  if (!previous_control_mode_initialized || previous_control_mode != current_mode) {
    resetStoredControllerTerms();
    previous_control_mode = current_mode;
    previous_control_mode_initialized = true;
  }
}

float derivativeEffort(float cable_force_N, const TensionPiParameters& pi, float dt_s, bool valid_dt) {
  if (!valid_dt || dt_s <= 0.0f || pi.kd_force == 0.0f || !isfinite(cable_force_N)) {
    previous_cable_force_valid = false;
    return 0.0f;
  }
  if (!previous_cable_force_valid) {
    previous_cable_force_N = cable_force_N;
    previous_cable_force_valid = true;
    return 0.0f;
  }

  const float measured_force_rate_N_per_s = (cable_force_N - previous_cable_force_N) / dt_s;
  previous_cable_force_N = cable_force_N;

  if (!isfinite(measured_force_rate_N_per_s)) {
    previous_cable_force_valid = false;
    return 0.0f;
  }
  return -pi.kd_force * measured_force_rate_N_per_s;
}

bool candidateIncreasesStoredIntegral(float integral_delta) {
  if (integral_delta == 0.0f) {
    return false;
  }
  const float candidate = integral_effort + integral_delta;
  return fabsf(candidate) > fabsf(integral_effort) &&
         (integral_effort == 0.0f || ((candidate > 0.0f) == (integral_effort > 0.0f)));
}

bool shouldAcceptIntegralUpdate(float error_N,
                                const TensionPiParameters& pi,
                                float dt_s,
                                bool previous_effort_was_limited,
                                float derivative_effort,
                                float lower_limit,
                                float upper_limit) {
  if (dt_s <= 0.0f || pi.ki_force == 0.0f || error_N == 0.0f) {
    return false;
  }

  const float integral_delta = pi.ki_force * error_N * dt_s;
  const float candidate_integral = clampFloat(integral_effort + integral_delta,
                                              -pi.integral_limit_effort,
                                              pi.integral_limit_effort);
  const float candidate_effort = pi.kp_force * error_N + candidate_integral + derivative_effort;

  // Generic downstream anti-windup: if the previous requested effort was limited by safety,
  // do not keep growing the integral in the same stored direction. Allow only updates that
  // reduce the stored integral magnitude.
  if (previous_effort_was_limited && candidateIncreasesStoredIntegral(integral_delta)) {
    return false;
  }

  // Controller-output anti-windup: if the candidate output is already saturated and the
  // error would drive it farther into saturation, freeze the integral for this frame.
  if (candidate_effort > upper_limit && integral_delta > 0.0f) {
    return false;
  }
  if (candidate_effort < lower_limit && integral_delta < 0.0f) {
    return false;
  }

  return true;
}

float piEffort(float error_N,
               const TensionPiParameters& pi,
               float dt_s,
               bool previous_effort_was_limited,
               float derivative_effort,
               float lower_limit,
               float upper_limit) {
  if (shouldAcceptIntegralUpdate(error_N, pi, dt_s, previous_effort_was_limited,
                                 derivative_effort,
                                 lower_limit, upper_limit)) {
    integral_effort += pi.ki_force * error_N * dt_s;
    integral_effort = clampFloat(integral_effort,
                                 -pi.integral_limit_effort,
                                 pi.integral_limit_effort);
  }

  const float requested_effort = pi.kp_force * error_N + integral_effort + derivative_effort;
  return clampFloat(requested_effort, lower_limit, upper_limit);
}

}  // namespace

void resetTensionControllerState() { resetPiState(); }

float computeTensionRequestedEffort(const CommandRequest& command,
                                    const CableForceOutput& cable,
                                    const RuntimeParameters& parameters,
                                    uint32_t timestamp_us,
                                    bool previous_effort_was_limited) {
  if (command.mode == ControlMode::IDLE ||
      command.mode == ControlMode::FAULT_RESET ||
      !command.motor_enable_request) {
    resetPiState();
    return 0.0f;
  }

  resetIntegralOnModeChange(command.mode);

  bool valid_dt = true;
  const float dt_s = validDtSeconds(timestamp_us, valid_dt);
  if (!valid_dt) {
    resetStoredControllerTerms();
  }

  const TensionPiParameters& pi = parameters.tension_pi;
  if (!isfinite(cable.cable_force_N)) {
    resetStoredControllerTerms();
    return 0.0f;
  }
  const float derivative_effort = derivativeEffort(cable.cable_force_N, pi, dt_s, valid_dt);

  if (command.mode == ControlMode::ASSIST) {
    const float error_N = command.target_force_N - cable.cable_force_N;

    // Assistance is wind-only. If target is reached or exceeded, request zero effort.
    if (error_N <= parameters.assist_target_force_deadband_N) {
      resetStoredControllerTerms();
      return 0.0f;
    }

    return piEffort(error_N, pi, dt_s, previous_effort_was_limited, derivative_effort, 0.0f, 1.0f);
  }

  if (command.mode == ControlMode::TRANSPARENCY) {
    float min_tension_N = parameters.transparency_min_tension_N;
    float max_tension_N = parameters.transparency_max_tension_N;
    if (max_tension_N < min_tension_N) {
      const float tmp = min_tension_N;
      min_tension_N = max_tension_N;
      max_tension_N = tmp;
    }

    if (cable.cable_force_N < min_tension_N) {
      const float error_N = min_tension_N - cable.cable_force_N;
      return piEffort(error_N, pi, dt_s, previous_effort_was_limited, derivative_effort, 0.0f, 1.0f);
    }

    if (cable.cable_force_N > max_tension_N) {
      const float error_N = max_tension_N - cable.cable_force_N;
      return piEffort(error_N, pi, dt_s, previous_effort_was_limited, derivative_effort, -1.0f, 0.0f);
    }

    resetStoredControllerTerms();
    return 0.0f;
  }

  resetPiState();
  return 0.0f;
}

}  // namespace exo
