#include "full_runtime_observability.h"

#include "types.h"

#include <string.h>

namespace exo {
namespace {

struct ObsState {
  const char* stage = "BOOT";
  uint32_t boot_ms = 0;
  uint32_t last_loop_us = 0;
  uint32_t last_emit_ms = 0;
  uint32_t loop_count = 0;
  uint32_t last_loop_gap_us = 0;
  uint32_t max_loop_gap_us = 0;

  uint32_t command_service_calls = 0;
  uint32_t command_lines = 0;
  uint32_t set_control_count = 0;
  uint32_t set_motor_enable_count = 0;
  uint32_t last_command_service_us = 0;
  uint32_t max_command_service_us = 0;
  int last_available_bytes = 0;

  uint32_t sensor_reads = 0;
  uint32_t last_sensor_us = 0;
  uint32_t max_sensor_us = 0;
  bool thigh_ok = false;
  bool shank_ok = false;
  bool as5600_ok = false;
  const char* thigh_reason = "not_configured";
  const char* shank_reason = "not_configured";
  const char* as5600_reason = "not_read_yet";
  uint32_t thigh_transitions = 0;
  uint32_t shank_transitions = 0;
  uint32_t as5600_transitions = 0;

  uint32_t wire1_restarts = 0;
  uint32_t wire1_rechecks = 0;
  uint32_t wire1_recovery_scheduled = 0;
  uint32_t wire1_recovery_attempts = 0;
  uint32_t wire1_recovery_success = 0;

  uint32_t motor_init_attempts = 0;
  uint32_t fault_cleanup_count = 0;
  MotorDriverState motor_state = MotorDriverState::DISABLED;
  bool motor_enable_request = false;

  uint32_t telemetry_attempted = 0;
  uint32_t telemetry_completed = 0;
  uint32_t last_serial_tx_us = 0;
  uint32_t max_serial_tx_us = 0;
  uint32_t debug_seq = 0;

  bool led_state = false;
  uint32_t last_led_ms = 0;
};

ObsState g_obs;

void printBool(Stream& output, bool value) { output.print(value ? 1 : 0); }

void emitTransition(Stream& output,
                    const char* sensor,
                    bool from,
                    bool to,
                    const char* reason) {
  output.print("DBG_EVT,uptime_ms=");
  output.print(millis() - g_obs.boot_ms);
  output.print(",kind=SENSOR_TRANSITION,name=");
  output.print(sensor);
  output.print(",from=");
  printBool(output, from);
  output.print(",to=");
  printBool(output, to);
  output.print(",reason=");
  output.println(reason == nullptr ? "unknown" : reason);
}

}  // namespace

void obsInitialize() {
  g_obs = ObsState();
  g_obs.boot_ms = millis();
  g_obs.last_loop_us = micros();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
}

void obsLoopEnter() {
  const uint32_t now_us = micros();
  const uint32_t gap_us = static_cast<uint32_t>(now_us - g_obs.last_loop_us);
  g_obs.last_loop_us = now_us;
  g_obs.last_loop_gap_us = gap_us;
  if (gap_us > g_obs.max_loop_gap_us) {
    g_obs.max_loop_gap_us = gap_us;
  }
  ++g_obs.loop_count;
  g_obs.stage = "LOOP_ENTER";

  const uint32_t now_ms = millis();
  if (static_cast<uint32_t>(now_ms - g_obs.last_led_ms) >= 500U) {
    g_obs.last_led_ms = now_ms;
    g_obs.led_state = !g_obs.led_state;
    digitalWrite(LED_BUILTIN, g_obs.led_state ? HIGH : LOW);
  }
}

void obsLoopExit() { g_obs.stage = "LOOP_EXIT"; }
void obsSetStage(const char* stage) { g_obs.stage = stage == nullptr ? "UNKNOWN" : stage; }

void obsCommandServiceBegin(int available_bytes) {
  g_obs.stage = "COMMAND_SERVICE_ENTER";
  ++g_obs.command_service_calls;
  g_obs.last_available_bytes = available_bytes;
}

void obsCommandServiceEnd(bool parsed_any, uint32_t elapsed_us) {
  g_obs.stage = "COMMAND_SERVICE_EXIT";
  g_obs.last_command_service_us = elapsed_us;
  if (elapsed_us > g_obs.max_command_service_us) {
    g_obs.max_command_service_us = elapsed_us;
  }
  if (parsed_any) {
    ++g_obs.command_lines;
  }
}

void obsNoteCommand(const char* command_name, bool motor_enable_request) {
  if (command_name == nullptr) {
    return;
  }
  if (strcmp(command_name, "SET_CONTROL") == 0 || strcmp(command_name, "LEGACY_CONTROL") == 0) {
    ++g_obs.set_control_count;
  } else if (strcmp(command_name, "SET_MOTOR_ENABLE") == 0) {
    ++g_obs.set_motor_enable_count;
  }
  g_obs.motor_enable_request = motor_enable_request;
}

void obsSensorReadBegin() { g_obs.stage = "SENSOR_READ_ENTER"; }

void obsSensorReadEnd(const SensorMeasurements& sensors,
                      const char* as5600_reason,
                      uint32_t elapsed_us) {
  g_obs.stage = "SENSOR_READ_EXIT";
  ++g_obs.sensor_reads;
  g_obs.last_sensor_us = elapsed_us;
  if (elapsed_us > g_obs.max_sensor_us) {
    g_obs.max_sensor_us = elapsed_us;
  }

  if (g_obs.sensor_reads > 1 && sensors.thigh_imu.ok != g_obs.thigh_ok) {
    ++g_obs.thigh_transitions;
  }
  if (g_obs.sensor_reads > 1 && sensors.shank_imu.ok != g_obs.shank_ok) {
    ++g_obs.shank_transitions;
  }
  if (g_obs.sensor_reads > 1 && sensors.motor_encoder_ok != g_obs.as5600_ok) {
    ++g_obs.as5600_transitions;
  }

  g_obs.thigh_ok = sensors.thigh_imu.ok;
  g_obs.shank_ok = sensors.shank_imu.ok;
  g_obs.as5600_ok = sensors.motor_encoder_ok;
  g_obs.thigh_reason = sensors.thigh_imu.failure_reason == nullptr ? "unknown" : sensors.thigh_imu.failure_reason;
  g_obs.shank_reason = sensors.shank_imu.failure_reason == nullptr ? "unknown" : sensors.shank_imu.failure_reason;
  g_obs.as5600_reason = as5600_reason == nullptr ? "unknown" : as5600_reason;
}

void obsNoteWire1Restart() { ++g_obs.wire1_restarts; }
void obsNoteWire1Recheck() { ++g_obs.wire1_rechecks; }
void obsNoteWire1RecoveryScheduled() { ++g_obs.wire1_recovery_scheduled; }
void obsNoteWire1RecoveryAttempt(bool recovered_any) {
  ++g_obs.wire1_recovery_attempts;
  if (recovered_any) {
    ++g_obs.wire1_recovery_success;
  }
}

void obsNoteMotorInitAttempt() { ++g_obs.motor_init_attempts; }
void obsNoteMotorState(MotorDriverState state, bool enable_request) {
  g_obs.motor_state = state;
  g_obs.motor_enable_request = enable_request;
}
void obsNoteFaultCleanup() { ++g_obs.fault_cleanup_count; }

void obsTelemetryBegin() {
  g_obs.stage = "SERIAL_TX_ENTER";
  ++g_obs.telemetry_attempted;
}
void obsTelemetryEnd(uint32_t elapsed_us) {
  g_obs.stage = "SERIAL_TX_EXIT";
  ++g_obs.telemetry_completed;
  g_obs.last_serial_tx_us = elapsed_us;
  if (elapsed_us > g_obs.max_serial_tx_us) {
    g_obs.max_serial_tx_us = elapsed_us;
  }
}

void obsMaybeEmit(Stream& output, uint32_t command_age_ms) {
  const uint32_t now_ms = millis();
  if (static_cast<uint32_t>(now_ms - g_obs.last_emit_ms) < 1000U) {
    return;
  }
  g_obs.last_emit_ms = now_ms;
  ++g_obs.debug_seq;

  output.print("DBG_OBS,seq=");
  output.print(g_obs.debug_seq);
  output.print(",uptime_ms=");
  output.print(now_ms - g_obs.boot_ms);
  output.print(",stage=");
  output.print(g_obs.stage);
  output.print(",loop_count=");
  output.print(g_obs.loop_count);
  output.print(",loop_gap_us=");
  output.print(g_obs.last_loop_gap_us);
  output.print(",max_loop_gap_us=");
  output.print(g_obs.max_loop_gap_us);
  output.print(",cmd_service_calls=");
  output.print(g_obs.command_service_calls);
  output.print(",cmd_lines=");
  output.print(g_obs.command_lines);
  output.print(",set_control_count=");
  output.print(g_obs.set_control_count);
  output.print(",set_enable_count=");
  output.print(g_obs.set_motor_enable_count);
  output.print(",cmd_available=");
  output.print(g_obs.last_available_bytes);
  output.print(",cmd_service_us=");
  output.print(g_obs.last_command_service_us);
  output.print(",max_cmd_service_us=");
  output.print(g_obs.max_command_service_us);
  output.print(",command_age_ms=");
  output.print(command_age_ms);
  output.print(",sensor_reads=");
  output.print(g_obs.sensor_reads);
  output.print(",sensor_us=");
  output.print(g_obs.last_sensor_us);
  output.print(",max_sensor_us=");
  output.print(g_obs.max_sensor_us);
  output.print(",thigh_ok=");
  printBool(output, g_obs.thigh_ok);
  output.print(",thigh_reason=");
  output.print(g_obs.thigh_reason);
  output.print(",shank_ok=");
  printBool(output, g_obs.shank_ok);
  output.print(",shank_reason=");
  output.print(g_obs.shank_reason);
  output.print(",as5600_ok=");
  printBool(output, g_obs.as5600_ok);
  output.print(",as5600_reason=");
  output.print(g_obs.as5600_reason);
  output.print(",thigh_transitions=");
  output.print(g_obs.thigh_transitions);
  output.print(",shank_transitions=");
  output.print(g_obs.shank_transitions);
  output.print(",as5600_transitions=");
  output.print(g_obs.as5600_transitions);
  output.print(",wire1_restarts=");
  output.print(g_obs.wire1_restarts);
  output.print(",wire1_rechecks=");
  output.print(g_obs.wire1_rechecks);
  output.print(",wire1_recovery_scheduled=");
  output.print(g_obs.wire1_recovery_scheduled);
  output.print(",wire1_recovery_attempts=");
  output.print(g_obs.wire1_recovery_attempts);
  output.print(",wire1_recovery_success=");
  output.print(g_obs.wire1_recovery_success);
  output.print(",motor_state=");
  output.print(motorDriverStateToString(g_obs.motor_state));
  output.print(",motor_enable_request=");
  printBool(output, g_obs.motor_enable_request);
  output.print(",motor_init_attempts=");
  output.print(g_obs.motor_init_attempts);
  output.print(",fault_cleanup_count=");
  output.print(g_obs.fault_cleanup_count);
  output.print(",telem_attempted=");
  output.print(g_obs.telemetry_attempted);
  output.print(",telem_completed=");
  output.print(g_obs.telemetry_completed);
  output.print(",serial_tx_us=");
  output.print(g_obs.last_serial_tx_us);
  output.print(",max_serial_tx_us=");
  output.println(g_obs.max_serial_tx_us);
}

}  // namespace exo
