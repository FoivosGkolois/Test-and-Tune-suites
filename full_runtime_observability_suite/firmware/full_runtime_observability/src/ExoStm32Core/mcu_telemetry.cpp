#include "mcu_telemetry.h"

#include <math.h>

#include "config.h"

namespace exo {
namespace {

struct LatchedTelemetryState {
  bool initialized = false;
  bool cable_force_ready = false;
  bool knee_angle_ready = false;
  bool motor_encoder_ready = false;
  bool imu_thigh_ready = false;
  bool imu_shank_ready = false;
  bool emg_1_ready = true;
  bool emg_2_ready = true;
  bool heel_contact_ready = true;
  AssistanceDecisionMode active_assistance_strategy = AssistanceDecisionMode::EMG_BASED;
  AssistanceDecisionState assistance_control_mode = AssistanceDecisionState::IDLE;
  FaultCode safety_fault_code = FaultCode::NONE;
  bool motor_driver_enable_request = false;
  MotorDriverState motor_state = MotorDriverState::DISABLED;
  bool simplefoc_initialized = false;
  bool motor_enabled = false;
};

LatchedTelemetryState latched_state;

void comma(Stream& output) { output.print(','); }
void printBool(Stream& output, bool value) { output.print(value ? 1 : 0); }
void printFloat(Stream& output, float value, int decimals = 3) {
  if (isfinite(value)) {
    output.print(value, decimals);
  } else {
    output.print("nan");
  }
}

void printKeyValue(Stream& output, const char* key, const char* value) {
  comma(output);
  output.print(key);
  output.print('=');
  output.print(value);
}

void printKeyValue(Stream& output, const char* key, int value) {
  comma(output);
  output.print(key);
  output.print('=');
  output.print(value);
}

void printKeyValue(Stream& output, const char* key, float value, int decimals = 3) {
  comma(output);
  output.print(key);
  output.print('=');
  printFloat(output, value, decimals);
}

void printEvent(Stream& output, const char* key, const char* value) {
  output.print("EVENT");
  comma(output);
  output.print(key);
  comma(output);
  output.print(value);
  output.println();
}

void printEvent(Stream& output, const char* key, bool value) {
  printEvent(output, key, value ? "1" : "0");
}

void maybeUpdateBool(Stream& output, const char* key, bool& stored, bool value, bool force, bool emit_events) {
  if (force || stored != value) {
    stored = value;
    if (emit_events) {
      printEvent(output, key, value);
    }
  }
}

void maybeUpdateString(Stream& output,
                       const char* key,
                       AssistanceDecisionMode& stored,
                       AssistanceDecisionMode value,
                       bool force,
                       bool emit_events) {
  if (force || stored != value) {
    stored = value;
    if (emit_events) {
      printEvent(output, key, assistanceDecisionModeToString(value));
    }
  }
}

void maybeUpdateString(Stream& output,
                       const char* key,
                       AssistanceDecisionState& stored,
                       AssistanceDecisionState value,
                       bool force,
                       bool emit_events) {
  if (force || stored != value) {
    stored = value;
    if (emit_events) {
      printEvent(output, key, assistanceDecisionStateToString(value));
    }
  }
}

void maybeUpdateString(Stream& output,
                       const char* key,
                       FaultCode& stored,
                       FaultCode value,
                       bool force,
                       bool emit_events) {
  if (force || stored != value) {
    stored = value;
    if (emit_events) {
      printEvent(output, key, faultCodeToString(value));
    }
  }
}

void maybeUpdateString(Stream& output,
                       const char* key,
                       MotorDriverState& stored,
                       MotorDriverState value,
                       bool force,
                       bool emit_events) {
  if (force || stored != value) {
    stored = value;
    if (emit_events) {
      printEvent(output, key, motorDriverStateToString(value));
    }
  }
}

const char* telemFieldsPipeSeparated() {
  return "sample_index|timestamp_us|"
         "cable_force_raw_adc|emg_1_raw_adc|emg_2_raw_adc|heel_fsr_raw_adc|heel_force_N|motor_encoder_raw|"
         "cable_force_N|cable_tension_limit_error_N|"
         "emg_1_envelope_adc_rms|emg_2_envelope_adc_rms|muscle_activation_bool|heel_contact_bool|"
         "knee_flexion_deg|knee_phi_deg|motor_angle_deg|motor_speed_deg_s|"
         "ramped_target_force_N|requested_effort_cmd|safe_effort_cmd|q_voltage_cmd_V|"
         "effort_was_limited|motor_output_was_blocked";
}

const char* stateFieldsPipeSeparated() {
  return "cable_force_ready|knee_angle_ready|motor_encoder_ready|"
         "imu_thigh_ready|imu_shank_ready|emg_1_ready|emg_2_ready|heel_contact_ready|"
         "active_assistance_strategy|assistance_control_mode|safety_fault_code|"
         "motor_driver_enable_request|motor_state|simplefoc_initialized|motor_enabled";
}

bool analogReady(int raw_adc) {
  // Arduino analog inputs do not expose an availability flag. This diagnostic
  // flag means the firmware acquired a bounded ADC value this frame.
  return raw_adc >= 0 && raw_adc <= 1023;
}

}  // namespace

void resetMcuTelemetryProtocolState() {
  latched_state = LatchedTelemetryState{};
}

void printMcuHello(const RuntimeParameters& parameters,
                   FirmwareProfile firmware_profile,
                   Stream& output) {
  output.print("HELLO");
  printKeyValue(output, "firmware_version", FIRMWARE_CORE_VERSION);
  printKeyValue(output, "protocol_version", static_cast<int>(MCU_PROTOCOL_VERSION));
  printKeyValue(output, "telemetry_schema_version", static_cast<int>(MCU_TELEMETRY_SCHEMA_VERSION));
  printKeyValue(output, "telem_rate_hz", static_cast<int>(1000000UL / SAMPLE_PERIOD_US));
  printKeyValue(output, "firmware_profile", firmwareProfileToString(firmware_profile));
  printKeyValue(output, "telem_fields", telemFieldsPipeSeparated());
  printKeyValue(output, "state_fields", stateFieldsPipeSeparated());
  printKeyValue(output, "cable_overtension_limit_N", parameters.cable_overtension_limit_N, 3);
  printKeyValue(output, "knee_extension_limit_deg", parameters.knee_extension_limit_deg, 3);
  printKeyValue(output, "assist_target_tension_N", parameters.assist_target_tension_N, 3);
  printKeyValue(output, "transparency_min_tension_N", parameters.transparency_min_tension_N, 3);
  printKeyValue(output, "transparency_max_tension_N", parameters.transparency_max_tension_N, 3);
  printKeyValue(output, "motor_q_voltage_limit_V", parameters.motor_driver.q_voltage_limit_V, 3);
  output.println();
}

void printMcuStateSnapshot(Stream& output) {
  output.print("STATE");
  comma(output);
  printBool(output, latched_state.cable_force_ready);
  comma(output);
  printBool(output, latched_state.knee_angle_ready);
  comma(output);
  printBool(output, latched_state.motor_encoder_ready);
  comma(output);
  printBool(output, latched_state.imu_thigh_ready);
  comma(output);
  printBool(output, latched_state.imu_shank_ready);
  comma(output);
  printBool(output, latched_state.emg_1_ready);
  comma(output);
  printBool(output, latched_state.emg_2_ready);
  comma(output);
  printBool(output, latched_state.heel_contact_ready);
  comma(output);
  output.print(assistanceDecisionModeToString(latched_state.active_assistance_strategy));
  comma(output);
  output.print(assistanceDecisionStateToString(latched_state.assistance_control_mode));
  comma(output);
  output.print(faultCodeToString(latched_state.safety_fault_code));
  comma(output);
  printBool(output, latched_state.motor_driver_enable_request);
  comma(output);
  output.print(motorDriverStateToString(latched_state.motor_state));
  comma(output);
  printBool(output, latched_state.simplefoc_initialized);
  comma(output);
  printBool(output, latched_state.motor_enabled);
  output.println();
}

void updateMcuLatchedState(const SensorMeasurements& sensors,
                           const CableForceOutput& cable,
                           const KneeAngleEstimate& knee_angle,
                           const AssistanceDecisionOutput& assist_decision,
                           const EffortLimitResult& effort_limit,
                           const MotorDriverOutput& motor_driver_output,
                           Stream& output,
                           bool emit_events) {
  const bool force = !latched_state.initialized;
  maybeUpdateBool(output, "cable_force_ready", latched_state.cable_force_ready, effort_limit.safety.cable_force_ready, force, emit_events);
  maybeUpdateBool(output, "knee_angle_ready", latched_state.knee_angle_ready, effort_limit.safety.knee_angle_ready, force, emit_events);
  maybeUpdateBool(output, "motor_encoder_ready", latched_state.motor_encoder_ready, sensors.motor_encoder_ok, force, emit_events);
  maybeUpdateBool(output, "imu_thigh_ready", latched_state.imu_thigh_ready, sensors.thigh_imu.ok, force, emit_events);
  maybeUpdateBool(output, "imu_shank_ready", latched_state.imu_shank_ready, sensors.shank_imu.ok, force, emit_events);
  maybeUpdateBool(output, "emg_1_ready", latched_state.emg_1_ready, analogReady(sensors.emg_1_raw_adc), force, emit_events);
  maybeUpdateBool(output, "emg_2_ready", latched_state.emg_2_ready, analogReady(sensors.emg_2_raw_adc), force, emit_events);
  maybeUpdateBool(output, "heel_contact_ready", latched_state.heel_contact_ready, analogReady(sensors.heel_force_raw_adc), force, emit_events);
  maybeUpdateString(output, "active_assistance_strategy", latched_state.active_assistance_strategy, assist_decision.decision_mode, force, emit_events);
  maybeUpdateString(output, "assistance_control_mode", latched_state.assistance_control_mode, assist_decision.assistance_control_mode, force, emit_events);
  maybeUpdateString(output, "safety_fault_code", latched_state.safety_fault_code, effort_limit.safety.fault, force, emit_events);
  maybeUpdateBool(output, "motor_driver_enable_request", latched_state.motor_driver_enable_request, effort_limit.motor_driver_enable_request, force, emit_events);
  maybeUpdateString(output, "motor_state", latched_state.motor_state, motor_driver_output.command.motor_state, force, emit_events);
  maybeUpdateBool(output, "simplefoc_initialized", latched_state.simplefoc_initialized, motor_driver_output.command.simplefoc_initialized, force, emit_events);
  maybeUpdateBool(output, "motor_enabled", latched_state.motor_enabled, motor_driver_output.command.motor_enabled, force, emit_events);
  latched_state.initialized = true;
  (void)cable;
  (void)knee_angle;
}

void printMcuTelemetryFrame(const SensorMeasurements& sensors,
                            const CableForceOutput& cable,
                            const MotorEncoderOutput& motor_encoder,
                            const EmgProcessingOutput& emg,
                            const HeelContactOutput& heel_contact,
                            const KneeAngleEstimate& knee_angle,
                            const AssistanceDecisionOutput& assist_decision,
                            const CommandRequest& ramped_request,
                            float requested_effort_cmd,
                            const EffortLimitResult& effort_limit,
                            const MotorDriverOutput& motor_driver_output,
                            Stream& output) {
  output.print("TELEM");
  comma(output);
  output.print(sensors.sample_index);
  comma(output);
  output.print(sensors.timestamp_us);
  comma(output);
  output.print(sensors.cable_force_raw_adc);
  comma(output);
  output.print(sensors.emg_1_raw_adc);
  comma(output);
  output.print(sensors.emg_2_raw_adc);
  comma(output);
  output.print(sensors.heel_force_raw_adc);
  comma(output);
  printFloat(output, heel_contact.heel_force_N, 3);
  comma(output);
  output.print(sensors.motor_encoder_raw);
  comma(output);
  printFloat(output, cable.cable_force_N, 3);
  comma(output);
  printFloat(output, cable.cable_tension_limit_error_N, 3);
  comma(output);
  printFloat(output, emg.emg_1_envelope_adc_rms, 3);
  comma(output);
  printFloat(output, emg.emg_2_envelope_adc_rms, 3);
  comma(output);
  printBool(output, emg.muscle_activation);
  comma(output);
  printBool(output, heel_contact.heel_contact);
  comma(output);
  printFloat(output, knee_angle.knee_angle_deg, 3);
  comma(output);
  printFloat(output, assist_decision.knee_phi_deg, 3);
  comma(output);
  printFloat(output, motor_encoder.motor_angle_deg, 3);
  comma(output);
  printFloat(output, motor_encoder.motor_speed_deg_s, 3);
  comma(output);
  printFloat(output, ramped_request.target_force_N, 3);
  comma(output);
  printFloat(output, requested_effort_cmd, 6);
  comma(output);
  printFloat(output, effort_limit.safe_effort_cmd, 6);
  comma(output);
  printFloat(output, motor_driver_output.command.q_voltage_cmd, 3);
  comma(output);
  printBool(output, effort_limit.effort_was_limited);
  comma(output);
  printBool(output, motor_driver_output.motor_output_was_blocked);
  output.println();
}

}  // namespace exo
