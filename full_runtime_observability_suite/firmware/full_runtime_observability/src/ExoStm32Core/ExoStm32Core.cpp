#include "ExoStm32Core.h"

#include "assistance_decision.h"
#include "assist_target_ramp.h"
#include "as5600_encoder_service.h"
#include "cable_force.h"
#include "command_parser.h"
#include "knee_angle.h"
#include "heel_contact_processing.h"
#include "emg_processing.h"
#include "full_runtime_observability.h"
#include "config.h"
#include "mcu_telemetry.h"
#include "motor_driver.h"
#include "motor_encoder.h"
#include "safety_supervisor.h"
#include "sensor_readout.h"
#include "tension_controller.h"
#include "types.h"

#include <math.h>

namespace exo {
namespace {

uint32_t sample_index = 0;
uint32_t last_sample_us = 0;
CommandRequest latest_command;
RuntimeParameters runtime_parameters;
FirmwareProfile active_firmware_profile = FirmwareProfile::FULL_WEARABLE_SAFETY;
bool telemetry_stream_enabled = false;
bool previous_effort_was_limited = false;

void initializeDefaultCommand() {
  latest_command.mode = ControlMode::IDLE;
  latest_command.target_force_N = 0.0f;
  latest_command.motor_enable_request = false;
  latest_command.valid = true;
  latest_command.received_time_ms = millis();
}

bool cableForceReady(const CableForceOutput& cable, const RuntimeParameters& parameters) {
  (void)parameters;
  return cable.force_valid &&
         isfinite(cable.cable_force_N) &&
         isfinite(cable.cable_tension_limit_error_N);
}

bool kneeAngleReady(const KneeAngleEstimate& knee_angle) {
  return knee_angle.valid && isfinite(knee_angle.knee_angle_deg);
}

float paperStyleKneePhiForSafetyDeg(const KneeAngleEstimate& knee_angle) {
  // Current knee_angle block reports flexion-style angle:
  //   0 deg ~= straight leg, larger value = more flexion.
  // Safety uses the paper-style knee convention:
  //   180 deg = straight leg, values above 180 deg = hyperextension.
  // Do not clamp here; the safety limit must be able to detect >180 deg.
  return 180.0f - knee_angle.knee_angle_deg;
}

SafetyLimiterInput buildSafetyLimiterInput(float requested_effort_cmd,
                                           const CommandRequest& host_command,
                                           const CommandRequest& control_request,
                                           const CableForceOutput& cable,
                                           const KneeAngleEstimate& knee_angle) {
  SafetyLimiterInput input;
  const uint32_t now_ms = millis();
  input.requested_effort_cmd = requested_effort_cmd;
  input.assistance_control_mode = control_request.mode;
  input.cable_force_ready_bool = cableForceReady(cable, runtime_parameters);
  input.cable_tension_limit_error_N = cable.cable_tension_limit_error_N;
  input.knee_angle_ready_bool = kneeAngleReady(knee_angle);
  input.knee_phi_deg = paperStyleKneePhiForSafetyDeg(knee_angle);
  input.knee_extension_limit_deg = runtime_parameters.knee_extension_limit_deg;
  input.command_valid_bool = host_command.valid;
  input.command_age_ms = static_cast<uint32_t>(now_ms - host_command.received_time_ms);
  input.command_timeout_ms = COMMAND_TIMEOUT_MS;
  input.motor_enable_request_bool = control_request.motor_enable_request;
  return input;
}

}  // namespace

void initializeFirmwareCore(Stream& comms) {
  initializeFirmwareCore(comms, FirmwareProfile::FULL_WEARABLE_SAFETY, true);
}

void initializeFirmwareCore(Stream& comms, FirmwareProfile profile) {
  initializeFirmwareCore(comms, profile, true);
}

void initializeFirmwareCore(Stream& comms, FirmwareProfile profile, bool telemetry_enabled) {
  (void)comms;
  (void)telemetry_enabled;
  active_firmware_profile = profile;
  obsInitialize();

  initializeMotorDriver();

  initializeSensorReadout();
  initializeCommandParser();
  resetMotorEncoderProcessor();
  resetKneeAngleProcessor();
  initializeEmgProcessing();
  initializeDefaultCommand();
  runtime_parameters = defaultRuntimeParameters();
  resetMcuTelemetryProtocolState();
  resetTensionControllerState();
  resetAssistTargetRampState();
  initializeAssistanceDecision();

  sample_index = 0;
  last_sample_us = micros();
  telemetry_stream_enabled = false;
  previous_effort_was_limited = false;
}

void updateFirmwareCore(Stream& comms) {
  updateFirmwareCore(comms, true);
}

void updateFirmwareCore(Stream& comms, bool telemetry_enabled) {
  obsLoopEnter();
  // Commands are always parsed. Protocol telemetry starts only after an explicit host START_TELEM.
  ProtocolCommandFlags protocol_flags;
  const uint32_t command_start_us = micros();
  obsCommandServiceBegin(comms.available());
  const bool parsed_command = readCommandFromStream(comms, latest_command, runtime_parameters, protocol_flags);
  obsCommandServiceEnd(parsed_command, static_cast<uint32_t>(micros() - command_start_us));

  if (protocol_flags.stop_telem) {
    telemetry_stream_enabled = false;
  }
  if (protocol_flags.request_hello) {
    printMcuHello(runtime_parameters, active_firmware_profile, comms);
  }
  if (protocol_flags.request_state) {
    printMcuStateSnapshot(comms);
  }
  if (protocol_flags.start_telem) {
    telemetry_stream_enabled = true;
    printMcuStateSnapshot(comms);
  }

  obsSetStage("MOTOR_FAST_ENTER");
  serviceMotorDriverFast();
  obsSetStage("MOTOR_FAST_EXIT");

  const uint32_t now_us = micros();
  if (static_cast<uint32_t>(now_us - last_sample_us) < SAMPLE_PERIOD_US) {
    obsMaybeEmit(comms, static_cast<uint32_t>(millis() - latest_command.received_time_ms));
    obsLoopExit();
    return;
  }
  last_sample_us = now_us;

  const uint32_t sensor_start_us = micros();
  obsSensorReadBegin();
  const SensorMeasurements sensors = readSensors(sample_index);
  const As5600EncoderSnapshot encoder_snapshot = getLastAs5600EncoderSnapshot();
  obsSensorReadEnd(
      sensors,
      encoder_snapshot.failure_reason,
      static_cast<uint32_t>(micros() - sensor_start_us));
  obsSetStage("PROCESSING_ENTER");
  const CableForceOutput cable = updateCableForce(sensors.cable_force_raw_adc, runtime_parameters);
  const MotorEncoderOutput motor_encoder = updateMotorEncoder(
      sensors.motor_encoder_ok, sensors.motor_encoder_raw, sensors.timestamp_us);
  const EmgProcessingOutput emg = updateEmgProcessing(
      sensors.emg_1_raw_adc, sensors.emg_2_raw_adc, runtime_parameters);
  const HeelContactOutput heel_contact = updateHeelContact(
      sensors.heel_force_raw_adc, runtime_parameters);
  const KneeAngleEstimate knee_angle = estimateCalibratedKneeAngle(sensors, runtime_parameters);

  const AssistanceDecisionOutput assist_decision = updateAssistanceDecision(
      emg, heel_contact, knee_angle, latest_command, runtime_parameters);

  const CommandRequest ramped_request = applyAssistTargetRamp(
      assist_decision.request, runtime_parameters, sensors.timestamp_us);
  const float requested_effort_cmd = computeTensionRequestedEffort(
      ramped_request, cable, runtime_parameters, sensors.timestamp_us, previous_effort_was_limited);
  const SafetyLimiterInput safety_input = buildSafetyLimiterInput(
      requested_effort_cmd, latest_command, ramped_request, cable, knee_angle);
  const EffortLimitResult effort_limit = limitEffortBySafety(safety_input);
  obsSetStage("MOTOR_UPDATE_ENTER");
  const MotorDriverOutput motor_driver_output = updateMotorDriverTarget(
      effort_limit.safe_effort_cmd, effort_limit.motor_driver_enable_request, runtime_parameters);
  obsNoteMotorState(
      motor_driver_output.command.motor_state,
      effort_limit.motor_driver_enable_request);
  obsSetStage("MOTOR_UPDATE_EXIT");
  if (effort_limit.safety.fault != FaultCode::NONE ||
      !effort_limit.motor_driver_enable_request ||
      motor_driver_output.command.motor_state == MotorDriverState::FAULT) {
    resetTensionControllerState();
  }
  previous_effort_was_limited = effort_limit.effort_was_limited ||
                                motor_driver_output.motor_output_was_blocked;

  const bool stream_telem = telemetry_enabled && telemetry_stream_enabled;
  obsSetStage("STATE_UPDATE_ENTER");
  updateMcuLatchedState(
      sensors, cable, knee_angle, assist_decision, effort_limit, motor_driver_output, comms, stream_telem);
  obsSetStage("STATE_UPDATE_EXIT");
  if (stream_telem) {
    const uint32_t serial_start_us = micros();
    obsTelemetryBegin();
    printMcuTelemetryFrame(
        sensors, cable, motor_encoder, emg, heel_contact, knee_angle, assist_decision,
        ramped_request, requested_effort_cmd, effort_limit, motor_driver_output, comms);
    obsTelemetryEnd(static_cast<uint32_t>(micros() - serial_start_us));
  }

  obsMaybeEmit(comms, static_cast<uint32_t>(millis() - latest_command.received_time_ms));
  ++sample_index;
  obsLoopExit();
}

}  // namespace exo
