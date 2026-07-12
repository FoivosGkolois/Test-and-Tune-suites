#include "assistance_decision.h"

#include <math.h>

namespace exo {
namespace {

float paperStyleKneePhiDeg(const KneeAngleEstimate& knee_angle) {
  if (!knee_angle.valid || !isfinite(knee_angle.knee_angle_deg)) {
    return 0.0f;
  }

  // Current knee_angle block reports flexion-style angle:
  //   0 deg ~= straight leg
  //   larger value = more flexion
  //
  // Assistance decision uses the paper-style convention:
  //   180 deg = straight leg
  //   lower value = more flexion
  const float knee_phi_deg = 180.0f - knee_angle.knee_angle_deg;
  if (knee_phi_deg < 0.0f) {
    return 0.0f;
  }
  if (knee_phi_deg > 180.0f) {
    return 180.0f;
  }
  return knee_phi_deg;
}

bool hostAllowsAutonomousDecision(const CommandRequest& host_command) {
  return host_command.valid &&
         host_command.mode != ControlMode::IDLE &&
         host_command.mode != ControlMode::FAULT_RESET;
}

CommandRequest makeRequest(ControlMode mode,
                           float target_force_N,
                           bool motor_enable_request,
                           uint32_t received_time_ms) {
  CommandRequest request;
  request.mode = mode;
  request.target_force_N = target_force_N;
  request.motor_enable_request = motor_enable_request;
  request.valid = true;
  request.received_time_ms = received_time_ms;
  return request;
}

AssistanceDecisionOutput baseOutput(const EmgProcessingOutput& emg,
                                    const HeelContactOutput& heel_contact,
                                    const KneeAngleEstimate& knee_angle,
                                    const RuntimeParameters& parameters) {
  AssistanceDecisionOutput output;
  output.decision_mode = parameters.assist_decision_mode;
  output.emg_1_envelope_adc_rms = emg.emg_1_envelope_adc_rms;
  output.emg_2_envelope_adc_rms = emg.emg_2_envelope_adc_rms;
  output.muscle_activation = emg.muscle_activation;
  output.heel_contact = heel_contact.heel_contact;
  output.knee_phi_deg = paperStyleKneePhiDeg(knee_angle);
  return output;
}

bool imuAngleRequestsAssist(float knee_phi_deg, const RuntimeParameters& parameters) {
  float min_angle_deg = parameters.assist_imu_min_assist_angle_deg;
  float max_angle_deg = parameters.assist_imu_max_assist_angle_deg;

  if (max_angle_deg < min_angle_deg) {
    const float tmp = min_angle_deg;
    min_angle_deg = max_angle_deg;
    max_angle_deg = tmp;
  }

  return knee_phi_deg >= min_angle_deg && knee_phi_deg <= max_angle_deg;
}

}  // namespace

void initializeAssistanceDecision() { resetAssistanceDecisionState(); }

void resetAssistanceDecisionState() {
  // Assistance decision is stateless. Signal filtering lives in the processing blocks.
}

AssistanceDecisionOutput updateAssistanceDecision(const EmgProcessingOutput& emg,
                                                  const HeelContactOutput& heel_contact,
                                                  const KneeAngleEstimate& knee_angle,
                                                  const CommandRequest& host_command,
                                                  const RuntimeParameters& parameters) {
  AssistanceDecisionOutput output = baseOutput(emg, heel_contact, knee_angle, parameters);

  if (!hostAllowsAutonomousDecision(host_command)) {
    output.assistance_control_mode = AssistanceDecisionState::IDLE;
    output.request = makeRequest(ControlMode::IDLE, 0.0f, false, host_command.received_time_ms);
    return output;
  }

  bool assist_requested = false;
  if (parameters.assist_decision_mode == AssistanceDecisionMode::EMG_BASED) {
    assist_requested = output.heel_contact && output.muscle_activation;
  } else {
    assist_requested = imuAngleRequestsAssist(output.knee_phi_deg, parameters);
  }

  if (assist_requested) {
    output.assistance_control_mode = AssistanceDecisionState::ASSIST;
    // Pass the configured assistance target unchanged. Range validation belongs to the safety supervisor.
    output.request = makeRequest(
        ControlMode::ASSIST,
        parameters.assist_target_tension_N,
        host_command.motor_enable_request,
        host_command.received_time_ms);
  } else {
    output.assistance_control_mode = AssistanceDecisionState::TRANSPARENCY;
    output.request = makeRequest(
        ControlMode::TRANSPARENCY,
        0.0f,
        host_command.motor_enable_request,
        host_command.received_time_ms);
  }

  return output;
}

const char* assistanceDecisionModeToString(AssistanceDecisionMode mode) {
  switch (mode) {
    case AssistanceDecisionMode::EMG_BASED:
      return "EMG_BASED";
    case AssistanceDecisionMode::IMU_BASED:
      return "IMU_BASED";
    default:
      return "UNKNOWN";
  }
}

const char* assistanceDecisionStateToString(AssistanceDecisionState state) {
  switch (state) {
    case AssistanceDecisionState::IDLE:
      return "IDLE";
    case AssistanceDecisionState::TRANSPARENCY:
      return "TRANSPARENCY";
    case AssistanceDecisionState::ASSIST:
      return "ASSIST";
    default:
      return "UNKNOWN";
  }
}

AssistanceDecisionMode parseAssistanceDecisionModeInt(int mode_code, bool& ok) {
  ok = true;
  if (mode_code == 0) {
    return AssistanceDecisionMode::EMG_BASED;
  }
  if (mode_code == 1) {
    return AssistanceDecisionMode::IMU_BASED;
  }
  ok = false;
  return AssistanceDecisionMode::EMG_BASED;
}

int assistanceDecisionModeToInt(AssistanceDecisionMode mode) {
  switch (mode) {
    case AssistanceDecisionMode::EMG_BASED:
      return 0;
    case AssistanceDecisionMode::IMU_BASED:
      return 1;
    default:
      return 0;
  }
}

}  // namespace exo
