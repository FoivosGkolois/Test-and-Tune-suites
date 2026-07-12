#pragma once

#include <Arduino.h>

#include "assistance_decision.h"
#include "assist_target_ramp.h"
#include "cable_force.h"
#include "emg_processing.h"
#include "heel_contact_processing.h"
#include "knee_angle.h"
#include "motor_encoder.h"
#include "sensor_readout.h"
#include "types.h"

namespace exo {

constexpr uint8_t MCU_PROTOCOL_VERSION = 2;
constexpr uint8_t MCU_TELEMETRY_SCHEMA_VERSION = 3;

void resetMcuTelemetryProtocolState();
void printMcuHello(const RuntimeParameters& parameters,
                   FirmwareProfile firmware_profile,
                   Stream& output);
void printMcuStateSnapshot(Stream& output);
void updateMcuLatchedState(const SensorMeasurements& sensors,
                           const CableForceOutput& cable,
                           const KneeAngleEstimate& knee_angle,
                           const AssistanceDecisionOutput& assist_decision,
                           const EffortLimitResult& effort_limit,
                           const MotorDriverOutput& motor_driver_output,
                           Stream& output,
                           bool emit_events);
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
                            Stream& output);

}  // namespace exo
