#pragma once

#include <Arduino.h>

#include "sensor_readout.h"
#include "types.h"

namespace exo {

void obsInitialize();
void obsLoopEnter();
void obsLoopExit();
void obsSetStage(const char* stage);

void obsCommandServiceBegin(int available_bytes);
void obsCommandServiceEnd(bool parsed_any, uint32_t elapsed_us);
void obsNoteCommand(const char* command_name, bool motor_enable_request);

void obsSensorReadBegin();
void obsSensorReadEnd(const SensorMeasurements& sensors,
                      const char* as5600_reason,
                      uint32_t elapsed_us);
void obsNoteWire1Restart();
void obsNoteWire1Recheck();
void obsNoteWire1RecoveryScheduled();
void obsNoteWire1RecoveryAttempt(bool recovered_any);

void obsNoteMotorInitAttempt();
void obsNoteMotorState(MotorDriverState state, bool enable_request);
void obsNoteFaultCleanup();

void obsTelemetryBegin();
void obsTelemetryEnd(uint32_t elapsed_us);
void obsMaybeEmit(Stream& output, uint32_t command_age_ms);

}  // namespace exo
