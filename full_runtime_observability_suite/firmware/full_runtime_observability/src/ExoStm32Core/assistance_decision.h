#pragma once

#include <Arduino.h>

#include "emg_processing.h"
#include "heel_contact_processing.h"
#include "knee_angle.h"
#include "types.h"

namespace exo {

struct AssistanceDecisionOutput {
  AssistanceDecisionMode decision_mode = AssistanceDecisionMode::EMG_BASED;

  // Functional output of the assistance decision block.
  // IDLE appears only when the host command does not allow autonomous assistance.
  AssistanceDecisionState assistance_control_mode = AssistanceDecisionState::TRANSPARENCY;

  // Request passed downstream to safety/control. In ASSIST this carries assist_target_tension_N.
  // In TRANSPARENCY this carries target_force_N = 0; slack correction is handled by
  // the tension controller using cable_tension_limit_error_N.
  CommandRequest request;

  // Debug/telemetry mirrors of the processed inputs used by the decision.
  float emg_1_envelope_adc_rms = 0.0f;
  float emg_2_envelope_adc_rms = 0.0f;
  bool muscle_activation = false;
  bool heel_contact = false;

  // Paper-style knee angle convention:
  // 180 deg = straight leg, lower value = more knee flexion.
  float knee_phi_deg = 0.0f;
};

void initializeAssistanceDecision();
void resetAssistanceDecisionState();
AssistanceDecisionOutput updateAssistanceDecision(const EmgProcessingOutput& emg,
                                                  const HeelContactOutput& heel_contact,
                                                  const KneeAngleEstimate& knee_angle,
                                                  const CommandRequest& host_command,
                                                  const RuntimeParameters& parameters);

const char* assistanceDecisionModeToString(AssistanceDecisionMode mode);
const char* assistanceDecisionStateToString(AssistanceDecisionState state);
AssistanceDecisionMode parseAssistanceDecisionModeInt(int mode_code, bool& ok);
int assistanceDecisionModeToInt(AssistanceDecisionMode mode);

}  // namespace exo
