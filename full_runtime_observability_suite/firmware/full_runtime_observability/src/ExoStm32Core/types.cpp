#include "types.h"

#include "config.h"

#include <string.h>

namespace exo {

const char* controlModeToString(ControlMode mode) {
  switch (mode) {
    case ControlMode::IDLE:
      return "IDLE";
    case ControlMode::TRANSPARENCY:
      return "TRANSPARENCY";
    case ControlMode::ASSIST:
      return "ASSIST";
    case ControlMode::FAULT_RESET:
      return "FAULT_RESET";
    default:
      return "UNKNOWN";
  }
}

const char* faultCodeToString(FaultCode fault) {
  switch (fault) {
    case FaultCode::NONE:
      return "NONE";
    case FaultCode::INVALID_EFFORT:
      return "INVALID_EFFORT";
    case FaultCode::CABLE_FORCE_NOT_READY:
      return "CABLE_FORCE_NOT_READY";
    case FaultCode::CABLE_OVERTENSION:
      return "CABLE_OVERTENSION";
    case FaultCode::KNEE_ANGLE_NOT_READY:
      return "KNEE_ANGLE_NOT_READY";
    case FaultCode::KNEE_EXTENSION_LIMIT:
      return "KNEE_EXTENSION_LIMIT";
    case FaultCode::COMMAND_TIMEOUT:
      return "COMMAND_TIMEOUT";
    case FaultCode::MOTOR_DISABLED:
      return "MOTOR_DISABLED";
    default:
      return "UNKNOWN";
  }
}

const char* firmwareProfileToString(FirmwareProfile profile) {
  switch (profile) {
    case FirmwareProfile::BENCH_DIRECT_MOTOR:
      return "BENCH_DIRECT_MOTOR";
    case FirmwareProfile::FULL_WEARABLE_SAFETY:
      return "FULL_WEARABLE_SAFETY";
    default:
      return "UNKNOWN";
  }
}

const char* motorDirectionToString(MotorDirection direction) {
  switch (direction) {
    case MotorDirection::OFF:
      return "OFF";
    case MotorDirection::WIND:
      return "WIND";
    case MotorDirection::UNWIND:
      return "UNWIND";
    default:
      return "UNKNOWN";
  }
}

const char* motorDriverStateToString(MotorDriverState state) {
  switch (state) {
    case MotorDriverState::DISABLED:
      return "DISABLED";
    case MotorDriverState::INIT_REQUIRED:
      return "INIT_REQUIRED";
    case MotorDriverState::INITIALIZING:
      return "INITIALIZING";
    case MotorDriverState::READY:
      return "READY";
    case MotorDriverState::FAULT:
      return "FAULT";
    default:
      return "UNKNOWN";
  }
}

ControlMode parseControlMode(const char* text, bool& ok) {
  ok = true;
  if (strcmp(text, "IDLE") == 0) {
    return ControlMode::IDLE;
  }
  if (strcmp(text, "TRANSPARENCY") == 0) {
    return ControlMode::TRANSPARENCY;
  }
  if (strcmp(text, "ASSIST") == 0) {
    return ControlMode::ASSIST;
  }
  if (strcmp(text, "FAULT_RESET") == 0) {
    return ControlMode::FAULT_RESET;
  }

  ok = false;
  return ControlMode::IDLE;
}

RuntimeParameters defaultRuntimeParameters() {
  RuntimeParameters params;

  params.tension_pi.kp_force = TENSION_KP_FORCE;
  params.tension_pi.ki_force = TENSION_KI_FORCE;
  params.tension_pi.kd_force = TENSION_KD_FORCE;
  params.tension_pi.integral_limit_effort = TENSION_INTEGRAL_LIMIT_EFFORT;

  params.assist_ramp.ramp_up_N_per_s = ASSIST_RAMP_UP_N_PER_S_DEFAULT;
  params.assist_ramp.ramp_down_N_per_s = ASSIST_RAMP_DOWN_N_PER_S_DEFAULT;

  params.motor_driver.motor_pole_pairs = MOTOR_DRIVER_POLE_PAIRS_DEFAULT;
  params.motor_driver.q_voltage_limit_V = MOTOR_DRIVER_Q_VOLTAGE_LIMIT_V_DEFAULT;
  params.motor_driver.supply_voltage_V = MOTOR_DRIVER_SUPPLY_VOLTAGE_V_DEFAULT;
  params.motor_driver.effort_deadband = MOTOR_DRIVER_EFFORT_DEADBAND_DEFAULT;
  params.motor_driver.direction_inverted = MOTOR_DRIVER_DIRECTION_INVERTED_DEFAULT;
  params.motor_driver.alignment_voltage_V = MOTOR_DRIVER_ALIGNMENT_VOLTAGE_V_DEFAULT;

  params.cable_force_scale_N_per_raw = CABLE_FORCE_SCALE_N_PER_RAW_DEFAULT;
  params.cable_force_offset_N = CABLE_FORCE_OFFSET_N_DEFAULT;
  params.cable_slack_threshold_N = CABLE_SLACK_THRESHOLD_N_DEFAULT;
  params.cable_overtension_limit_N = CABLE_OVERTENSION_LIMIT_N_DEFAULT;
  params.fsr_lookup.fixed_resistor_ohm = FSR_FIXED_RESISTOR_OHM_DEFAULT;
  params.fsr_lookup.adc_max = FSR_ADC_MAX_DEFAULT;
  params.knee_extension_limit_deg = KNEE_EXTENSION_LIMIT_DEG_DEFAULT;

  params.assist_decision_mode = ASSIST_DECISION_MODE_DEFAULT == 1 ? AssistanceDecisionMode::IMU_BASED : AssistanceDecisionMode::EMG_BASED;
  params.assist_target_tension_N = ASSIST_TARGET_TENSION_N_DEFAULT;
  params.assist_target_force_deadband_N = ASSIST_TARGET_FORCE_DEADBAND_N_DEFAULT;
  params.transparency_min_tension_N = TRANSPARENCY_MIN_TENSION_N_DEFAULT;
  params.transparency_max_tension_N = TRANSPARENCY_MAX_TENSION_N_DEFAULT;
  params.assist_emg_window_samples = ASSIST_EMG_WINDOW_SAMPLES_DEFAULT;
  params.assist_emg_active_threshold_adc_rms = ASSIST_EMG_ACTIVE_THRESHOLD_ADC_RMS_DEFAULT;
  params.assist_heel_contact_threshold_adc = ASSIST_HEEL_CONTACT_THRESHOLD_ADC_DEFAULT;
  params.assist_heel_contact_threshold_N = ASSIST_HEEL_CONTACT_THRESHOLD_N_DEFAULT;
  params.assist_imu_min_assist_angle_deg = ASSIST_IMU_MIN_ASSIST_ANGLE_DEG_DEFAULT;
  params.assist_imu_max_assist_angle_deg = ASSIST_IMU_MAX_ASSIST_ANGLE_DEG_DEFAULT;
  params.assist_imu_thigh_offset_deg = ASSIST_IMU_THIGH_OFFSET_DEG_DEFAULT;
  params.assist_imu_shank_offset_deg = ASSIST_IMU_SHANK_OFFSET_DEG_DEFAULT;
  params.assist_imu_relative_angle_sign = ASSIST_IMU_RELATIVE_ANGLE_SIGN_DEFAULT;

  params.knee_imu_rotation_axis = KNEE_IMU_ROTATION_AXIS_DEFAULT;
  params.knee_imu_gyro_rate_sign = KNEE_IMU_GYRO_RATE_SIGN_DEFAULT;
  params.knee_imu_acc_axis_1_sign = KNEE_IMU_ACC_AXIS_1_SIGN_DEFAULT;
  params.knee_imu_acc_axis_2_sign = KNEE_IMU_ACC_AXIS_2_SIGN_DEFAULT;
  params.knee_imu_straight_leg_offset_deg = KNEE_IMU_STRAIGHT_LEG_OFFSET_DEG_DEFAULT;
  params.knee_imu_gyro_deadband_deg_s = KNEE_IMU_GYRO_DEADBAND_DEG_S_DEFAULT;
  params.knee_imu_thigh_gyro_bias_deg_s = KNEE_IMU_THIGH_GYRO_BIAS_DEG_S_DEFAULT;
  params.knee_imu_shank_gyro_bias_deg_s = KNEE_IMU_SHANK_GYRO_BIAS_DEG_S_DEFAULT;
  params.knee_imu_filter_alpha_stable = KNEE_IMU_FILTER_ALPHA_STABLE_DEFAULT;
  params.knee_imu_filter_alpha_dynamic = KNEE_IMU_FILTER_ALPHA_DYNAMIC_DEFAULT;
  params.knee_imu_acc_full_trust_deviation_g = KNEE_IMU_ACC_FULL_TRUST_DEVIATION_G_DEFAULT;
  params.knee_imu_acc_no_trust_deviation_g = KNEE_IMU_ACC_NO_TRUST_DEVIATION_G_DEFAULT;
  params.knee_imu_max_accel_correction_deg = KNEE_IMU_MAX_ACCEL_CORRECTION_DEG_DEFAULT;
  return params;
}

}  // namespace exo
