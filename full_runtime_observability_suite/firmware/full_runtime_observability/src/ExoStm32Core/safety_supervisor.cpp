#include "safety_supervisor.h"

#include <math.h>

namespace exo {
namespace {

constexpr float EFFORT_EPSILON = 1.0e-6f;

float clampFloat(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

bool finiteFloat(float value) { return isfinite(value); }

bool effortsDiffer(float a, float b) { return fabsf(a - b) > EFFORT_EPSILON; }

bool safeIdleRequested(const SafetyLimiterInput& input, float requested_effort_cmd) {
  return !input.motor_enable_request_bool &&
         finiteFloat(requested_effort_cmd) &&
         fabsf(requested_effort_cmd) <= EFFORT_EPSILON;
}

}  // namespace

EffortLimitResult limitEffortBySafety(const SafetyLimiterInput& input) {
  EffortLimitResult result;
  result.safe_effort_cmd = 0.0f;
  result.motor_driver_enable_request = false;
  result.effort_was_limited = false;

  SafetyStatus status;
  status.command_fresh = input.command_valid_bool &&
                         input.command_age_ms <= input.command_timeout_ms;
  status.motor_allowed = false;
  status.cable_force_ready = input.cable_force_ready_bool;
  status.knee_angle_ready = input.knee_angle_ready_bool;
  status.active_mode = input.assistance_control_mode;
  status.fault = FaultCode::NONE;

  float requested = 0.0f;
  bool requested_was_clamped = false;
  const bool safe_idle = safeIdleRequested(input, input.requested_effort_cmd);
  if (!finiteFloat(input.requested_effort_cmd)) {
    status.fault = FaultCode::INVALID_EFFORT;
  } else {
    requested = clampFloat(input.requested_effort_cmd, -1.0f, 1.0f);
    requested_was_clamped = effortsDiffer(requested, input.requested_effort_cmd);

    if (!input.cable_force_ready_bool || !finiteFloat(input.cable_tension_limit_error_N)) {
      status.fault = FaultCode::CABLE_FORCE_NOT_READY;
    } else if (input.cable_tension_limit_error_N > 0.0f) {
      status.fault = FaultCode::CABLE_OVERTENSION;
    } else if (!input.knee_angle_ready_bool || !finiteFloat(input.knee_phi_deg)) {
      status.fault = FaultCode::KNEE_ANGLE_NOT_READY;
    } else if (!finiteFloat(input.knee_extension_limit_deg) ||
               input.knee_phi_deg >= input.knee_extension_limit_deg) {
      status.fault = FaultCode::KNEE_EXTENSION_LIMIT;
    } else if (safe_idle) {
      status.fault = FaultCode::NONE;
    } else if (!status.command_fresh) {
      status.fault = FaultCode::COMMAND_TIMEOUT;
    } else if (!input.motor_enable_request_bool) {
      status.fault = FaultCode::MOTOR_DISABLED;
    }
  }

  if (status.fault == FaultCode::NONE) {
    result.motor_driver_enable_request = input.motor_enable_request_bool;
    if (input.assistance_control_mode == ControlMode::ASSIST) {
      result.safe_effort_cmd = clampFloat(requested, 0.0f, 1.0f);
    } else if (input.assistance_control_mode == ControlMode::TRANSPARENCY) {
      result.safe_effort_cmd = requested;
    } else {
      result.safe_effort_cmd = 0.0f;
    }
    if (!result.motor_driver_enable_request) {
      result.safe_effort_cmd = 0.0f;
    }
  } else {
    result.safe_effort_cmd = 0.0f;
    result.motor_driver_enable_request = false;
  }

  status.motor_allowed = result.motor_driver_enable_request;

  result.effort_was_limited = requested_was_clamped ||
                              effortsDiffer(result.safe_effort_cmd, requested) ||
                              (status.fault != FaultCode::NONE &&
                               finiteFloat(input.requested_effort_cmd) &&
                               fabsf(input.requested_effort_cmd) > EFFORT_EPSILON);
  result.safety = status;
  return result;
}

}  // namespace exo
