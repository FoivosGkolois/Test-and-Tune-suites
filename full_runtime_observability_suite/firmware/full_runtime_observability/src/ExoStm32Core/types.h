#pragma once

#include <Arduino.h>

namespace exo {

enum class FirmwareProfile : uint8_t {
  BENCH_DIRECT_MOTOR = 1,
  FULL_WEARABLE_SAFETY = 2
};

enum class ControlMode : uint8_t {
  IDLE = 0,
  TRANSPARENCY = 1,
  ASSIST = 2,
  FAULT_RESET = 3
};

enum class AssistanceDecisionMode : uint8_t {
  EMG_BASED = 0,
  IMU_BASED = 1
};

enum class AssistanceDecisionState : uint8_t {
  IDLE = 0,
  TRANSPARENCY = 1,
  ASSIST = 2
};

enum class FaultCode : uint8_t {
  NONE = 0,
  INVALID_EFFORT = 1,
  CABLE_FORCE_NOT_READY = 2,
  CABLE_OVERTENSION = 3,
  KNEE_ANGLE_NOT_READY = 4,
  KNEE_EXTENSION_LIMIT = 5,
  COMMAND_TIMEOUT = 6,
  MOTOR_DISABLED = 7
};

enum class MotorDirection : int8_t {
  OFF = 0,
  WIND = 1,
  UNWIND = -1
};

enum class MotorDriverState : uint8_t {
  DISABLED = 0,
  INIT_REQUIRED = 1,
  INITIALIZING = 2,
  READY = 3,
  FAULT = 4
};

struct CommandRequest {
  ControlMode mode = ControlMode::IDLE;
  float target_force_N = 0.0f;
  bool motor_enable_request = false;
  bool valid = false;
  uint32_t received_time_ms = 0;
};

struct TensionPiParameters {
  // Outer force PID gains. Output is normalized requested effort in [-1, +1].
  float kp_force = 0.0314f;
  float ki_force = 0.0f;
  float kd_force = 0.0f;

  // Anti-windup clamp for the integral term contribution to requested effort.
  float integral_limit_effort = 0.25f;
};

struct AssistRampParameters {
  // Limits the rate of change of target_force_N before the PI controller sees it.
  float ramp_up_N_per_s = 40.0f;
  float ramp_down_N_per_s = 60.0f;
};

struct MotorDriverParameters {
  int motor_pole_pairs = 11;
  float q_voltage_limit_V = 3.0f;
  float supply_voltage_V = 12.0f;
  float effort_deadband = 0.03f;
  bool direction_inverted = false;
  float alignment_voltage_V = 2.0f;
};

constexpr size_t FSR_LOOKUP_TABLE_SIZE = 10;

struct FsrLookupParameters {
  float force_table_kg[FSR_LOOKUP_TABLE_SIZE] = {
      10.0f, 7.0f, 4.0f, 2.0f, 1.0f, 0.52f, 0.26f, 0.1f, 0.05f, 0.02f};
  float resistance_table_kohm[FSR_LOOKUP_TABLE_SIZE] = {
      0.26f, 0.31f, 0.45f, 0.75f, 1.1f, 2.1f, 3.3f, 6.3f, 10.0f, 30.0f};
  size_t table_count = FSR_LOOKUP_TABLE_SIZE;
  float fixed_resistor_ohm = 3300.0f;
  int adc_max = 1023;
};

struct RuntimeParameters {
  TensionPiParameters tension_pi;
  AssistRampParameters assist_ramp;
  MotorDriverParameters motor_driver;
  FsrLookupParameters fsr_lookup;
  float cable_force_scale_N_per_raw = 0.0f;
  float cable_force_offset_N = 0.0f;
  float cable_slack_threshold_N = 5.0f;
  float cable_overtension_limit_N = 80.0f;
  float knee_extension_limit_deg = 180.0f;

  AssistanceDecisionMode assist_decision_mode = AssistanceDecisionMode::EMG_BASED;
  float assist_target_tension_N = 25.0f;
  float assist_target_force_deadband_N = 0.5f;
  float transparency_min_tension_N = 4.5f;
  float transparency_max_tension_N = 6.5f;
  int assist_emg_window_samples = 20;
  float assist_emg_active_threshold_adc_rms = 35.0f;
  int assist_heel_contact_threshold_adc = 300;
  float assist_heel_contact_threshold_N = 2.75f;
  float assist_imu_min_assist_angle_deg = 0.0f;
  float assist_imu_max_assist_angle_deg = 50.0f;
  float assist_imu_thigh_offset_deg = 0.0f;
  float assist_imu_shank_offset_deg = 0.0f;
  float assist_imu_relative_angle_sign = 1.0f;

  int knee_imu_rotation_axis = 1;
  float knee_imu_gyro_rate_sign = 1.0f;
  float knee_imu_acc_axis_1_sign = -1.0f;
  float knee_imu_acc_axis_2_sign = 1.0f;
  float knee_imu_straight_leg_offset_deg = 0.0f;
  float knee_imu_gyro_deadband_deg_s = 1.0f;
  float knee_imu_thigh_gyro_bias_deg_s = 0.0f;
  float knee_imu_shank_gyro_bias_deg_s = 0.0f;
  float knee_imu_filter_alpha_stable = 0.90f;
  float knee_imu_filter_alpha_dynamic = 0.975f;
  float knee_imu_acc_full_trust_deviation_g = 0.06f;
  float knee_imu_acc_no_trust_deviation_g = 0.30f;
  float knee_imu_max_accel_correction_deg = 10.0f;
};

struct SafetyStatus {
  bool command_fresh = false;
  bool motor_allowed = false;
  bool cable_force_ready = false;
  bool knee_angle_ready = false;
  ControlMode active_mode = ControlMode::IDLE;
  FaultCode fault = FaultCode::NONE;
};

struct SafetyLimiterInput {
  float requested_effort_cmd = 0.0f;
  ControlMode assistance_control_mode = ControlMode::IDLE;

  bool cable_force_ready_bool = false;
  float cable_tension_limit_error_N = 0.0f;

  bool knee_angle_ready_bool = false;
  float knee_phi_deg = 0.0f;
  float knee_extension_limit_deg = 180.0f;

  bool command_valid_bool = false;
  uint32_t command_age_ms = 0;
  uint32_t command_timeout_ms = 0;

  bool motor_enable_request_bool = false;
};

struct EffortLimitResult {
  float safe_effort_cmd = 0.0f;
  bool motor_driver_enable_request = false;
  bool effort_was_limited = false;
  SafetyStatus safety;
};

struct MotorOutputCommand {
  // Safety-limited normalized motor effort after the motor-driver state gate.
  // Positive effort winds/increases cable tension; negative effort unwinds/reduces cable tension.
  float normalized_effort = 0.0f;

  // Compatibility telemetry fields. With the SimpleFOC backend, pwm is an estimated magnitude
  // from q_voltage_cmd and q_voltage_limit_V, not a manually generated phase PWM output.
  int pwm = 0;
  MotorDirection direction = MotorDirection::OFF;
  float q_voltage_cmd = 0.0f;
  MotorDriverState motor_state = MotorDriverState::DISABLED;
  bool simplefoc_initialized = false;
  bool motor_enabled = false;
};

struct MotorDriverOutput {
  MotorOutputCommand command;
  bool motor_output_was_blocked = false;
};

const char* controlModeToString(ControlMode mode);
const char* faultCodeToString(FaultCode fault);
const char* motorDirectionToString(MotorDirection direction);
const char* motorDriverStateToString(MotorDriverState state);
const char* firmwareProfileToString(FirmwareProfile profile);
ControlMode parseControlMode(const char* text, bool& ok);
RuntimeParameters defaultRuntimeParameters();

}  // namespace exo
