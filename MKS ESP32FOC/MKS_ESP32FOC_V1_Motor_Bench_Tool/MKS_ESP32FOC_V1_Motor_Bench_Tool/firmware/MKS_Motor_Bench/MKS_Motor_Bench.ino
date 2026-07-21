#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>

#include "BenchPid.h"
#include "bench_common.h"

using namespace bench;

namespace {

// MKS ESP32 FOC V1.0 - Motor 0 only.
constexpr int MOTOR_POLE_PAIRS = 11;
constexpr int M0_PWM_A = 32;
constexpr int M0_PWM_B = 33;
constexpr int M0_PWM_C = 25;
constexpr int M0_ENABLE = 22;
constexpr int M1_ENABLE = 12;
constexpr int M0_SDA = 19;
constexpr int M0_SCL = 18;
constexpr int CURRENT_A_PIN = 39;
constexpr int CURRENT_B_PIN = 36;
constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t AS5600_STATUS_REGISTER = 0x0B;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMPLIFIER_GAIN = 50.0f;
constexpr uint32_t OUTER_CONTROL_PERIOD_US = 1000;  // 1 kHz
constexpr uint32_t MAGNET_CHECK_PERIOD_MS = 100;
constexpr uint32_t OVERCURRENT_DEBOUNCE_MS = 100;
constexpr float TWO_PI_F = 6.28318530718f;

TwoWire encoder_bus(0);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, M0_ENABLE);
BLDCMotor motor(MOTOR_POLE_PAIRS);
InlineCurrentSense current_sense(SHUNT_OHM, AMPLIFIER_GAIN, CURRENT_A_PIN, CURRENT_B_PIN);
LineReader line_reader;
BenchPid position_pid;
BenchPid velocity_pid;

const char* fault_code = "NONE";
bool telemetry_enabled = false;
bool init_attempted = false;
bool foc_ready = false;
bool armed = false;
bool running = false;
bool estop_latched = false;

float supply_voltage_v = 12.0f;
float driver_voltage_limit_v = 3.0f;
float alignment_voltage_v = 1.5f;
float max_current_a = 0.50f;
float max_velocity_rad_s = 12.0f;
float min_position_rad = -3.14159f;
float max_position_rad = 3.14159f;
float max_test_duration_s = 10.0f;
float stall_current_a = 0.25f;
float stall_velocity_rad_s = 0.08f;
float stall_time_s = 0.60f;
float current_slew_a_s = 2.0f;
float torque_constant_nm_a = 0.0f;  // zero means unknown/not calibrated
int direction_sign = 1;

float current_p = 2.0f;
float current_i = 200.0f;
BenchPidConfig position_pid_config{0.45f, 0.0f, 0.025f, 0.50f, 0.0f, 0.020f, 0.010f};
BenchPidConfig velocity_pid_config{0.12f, 0.02f, 0.000f, 0.50f, 2.0f, 0.020f, 0.020f};

enum class ControlMode { TORQUE, VELOCITY, POSITION };
enum class ProfileKind { HOLD, RAMP, SINE };
ControlMode control_mode = ControlMode::TORQUE;
ProfileKind profile_kind = ProfileKind::HOLD;

float user_target = 0.0f;
float profile_p1 = 0.0f;
float profile_p2 = 0.0f;
float profile_p3 = 0.0f;
float profile_duration_s = 5.0f;
float generated_target = 0.0f;
float user_iq_command_a = 0.0f;
float physical_iq_command_a = 0.0f;
float zero_offset_raw_rad = 0.0f;

uint32_t sample_index = 0;
uint32_t last_host_contact_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t last_outer_control_us = 0;
uint32_t last_magnet_check_ms = 0;
uint32_t test_start_ms = 0;
uint32_t stall_start_ms = 0;
uint32_t overcurrent_start_ms = 0;
uint8_t magnet_status_register = 0;
uint8_t consecutive_bad_magnet = 0;
const char* magnet_status = "UNKNOWN";

float relativeAngleRad() {
  const float raw = foc_ready ? motor.shaft_angle : sensor.getAngle();
  return static_cast<float>(direction_sign) * (raw - zero_offset_raw_rad);
}

float relativeVelocityRadS() {
  const float raw = foc_ready ? motor.shaft_velocity : sensor.getVelocity();
  return static_cast<float>(direction_sign) * raw;
}

const char* modeName() {
  switch (control_mode) {
    case ControlMode::TORQUE: return "TORQUE";
    case ControlMode::VELOCITY: return "VELOCITY";
    case ControlMode::POSITION: return "POSITION";
  }
  return "UNKNOWN";
}

const char* profileName() {
  switch (profile_kind) {
    case ProfileKind::HOLD: return "HOLD";
    case ProfileKind::RAMP: return "RAMP";
    case ProfileKind::SINE: return "SINE";
  }
  return "UNKNOWN";
}

const char* stateName() {
  if (estop_latched) return "ESTOP";
  if (strcmp(fault_code, "NONE") != 0) return "FAULT";
  if (running) return "RUNNING";
  if (armed) return "ARMED";
  if (foc_ready) return "FOC_READY";
  if (init_attempted) return "INIT_FAILED";
  return "SAFE_IDLE";
}

bool readAs5600Status() {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  encoder_bus.write(AS5600_STATUS_REGISTER);
  if (encoder_bus.endTransmission(false) != 0) return false;
  const size_t received = encoder_bus.requestFrom(
      static_cast<int>(AS5600_ADDRESS), 1, static_cast<int>(true));
  if (received != 1) return false;
  magnet_status_register = static_cast<uint8_t>(encoder_bus.read());
  magnet_status = magnetStatusName(magnet_status_register);
  return true;
}

void stopTest(const char* reason = nullptr) {
  running = false;
  user_iq_command_a = 0.0f;
  physical_iq_command_a = 0.0f;
  generated_target = 0.0f;
  position_pid.reset();
  velocity_pid.reset();
  stall_start_ms = 0;
  overcurrent_start_ms = 0;
  if (foc_ready) motor.move(0.0f);
  if (reason != nullptr) sendEvent("INFO", "TEST_STOPPED", reason);
}

void disarmMotor(const char* reason = nullptr) {
  stopTest();
  if (foc_ready) {
    motor.move(0.0f);
    motor.disable();
  } else {
    driver.disable();
  }
  armed = false;
  if (reason != nullptr) sendEvent("WARN", "MOTOR_DISARMED", reason);
}

void latchFault(const char* code, const char* detail = nullptr) {
  fault_code = code;
  disarmMotor();
  sendEvent("ERROR", code, detail);
}

void updatePidLimits() {
  position_pid_config.output_limit = max_current_a;
  velocity_pid_config.output_limit = max_current_a;
  position_pid.configure(position_pid_config);
  velocity_pid.configure(velocity_pid_config);
  motor.current_limit = max_current_a;
}

bool initializeFocOnce() {
  if (foc_ready) return true;
  if (init_attempted || estop_latched || strcmp(fault_code, "NONE") != 0) return false;
  init_attempted = true;
  sendEvent("INFO", "FOC_INIT_BEGIN", "MOTOR_WILL_ALIGN");

  driver.voltage_power_supply = supply_voltage_v;
  driver.voltage_limit = driver_voltage_limit_v;
  if (!driver.init()) {
    fault_code = "DRIVER_INIT";
    driver.disable();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }
  driver.disable();

  current_sense.linkDriver(&driver);
  if (!current_sense.init()) {
    fault_code = "CURRENT_SENSE_INIT";
    driver.disable();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.linkCurrentSense(&current_sense);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  motor.voltage_sensor_align = alignment_voltage_v;
  motor.voltage_limit = driver_voltage_limit_v;
  motor.current_limit = max_current_a;
  motor.PID_current_q.P = current_p;
  motor.PID_current_q.I = current_i;
  motor.PID_current_d.P = current_p;
  motor.PID_current_d.I = current_i;
  motor.LPF_current_q.Tf = 0.002f;
  motor.LPF_current_d.Tf = 0.002f;

  if (!motor.init()) {
    fault_code = "MOTOR_INIT";
    driver.disable();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }
  if (!motor.initFOC()) {
    fault_code = "FOC_ALIGNMENT";
    driver.disable();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

  foc_ready = true;
  zero_offset_raw_rad = motor.shaft_angle;
  updatePidLimits();
  motor.move(0.0f);
  motor.disable();
  armed = false;
  fault_code = "NONE";
  sendEvent("INFO", "FOC_INIT_OK", "CURRENT_FOC;MOTOR_DISABLED;ZERO_SET");
  return true;
}

float profileTarget(float elapsed_s) {
  switch (profile_kind) {
    case ProfileKind::HOLD:
      return profile_p1;
    case ProfileKind::RAMP: {
      const float ramp_s = fmaxf(0.01f, profile_p3);
      const float u = clampFloat(elapsed_s / ramp_s, 0.0f, 1.0f);
      return profile_p1 + (profile_p2 - profile_p1) * u;
    }
    case ProfileKind::SINE:
      return profile_p1 + profile_p2 * sinf(TWO_PI_F * fmaxf(0.01f, profile_p3) * elapsed_s);
  }
  return 0.0f;
}

float slewLimit(float desired, float previous, float max_rate, float dt_s) {
  if (max_rate <= 0.0f) return desired;
  const float step = max_rate * dt_s;
  return previous + clampFloat(desired - previous, -step, step);
}

void updateOuterControl(float dt_s) {
  if (!running) {
    user_iq_command_a = slewLimit(0.0f, user_iq_command_a, current_slew_a_s, dt_s);
    physical_iq_command_a = static_cast<float>(direction_sign) * user_iq_command_a;
    return;
  }

  const float elapsed_s = (millis() - test_start_ms) / 1000.0f;
  generated_target = profileTarget(elapsed_s);

  float desired_iq = 0.0f;
  if (control_mode == ControlMode::TORQUE) {
    desired_iq = generated_target;
  } else if (control_mode == ControlMode::VELOCITY) {
    desired_iq = velocity_pid.update(generated_target - relativeVelocityRadS(), dt_s);
  } else {
    desired_iq = position_pid.update(generated_target - relativeAngleRad(), dt_s);
  }

  desired_iq = clampFloat(desired_iq, -max_current_a, max_current_a);
  user_iq_command_a = slewLimit(desired_iq, user_iq_command_a, current_slew_a_s, dt_s);
  user_iq_command_a = clampFloat(user_iq_command_a, -max_current_a, max_current_a);
  physical_iq_command_a = static_cast<float>(direction_sign) * user_iq_command_a;
}

void runSafetyChecks() {
  if (!running) return;
  const uint32_t now = millis();
  const float elapsed_s = (now - test_start_ms) / 1000.0f;
  const float angle = relativeAngleRad();
  const float velocity = relativeVelocityRadS();
  const float measured_iq_user = static_cast<float>(direction_sign) * motor.current.q;

  if (elapsed_s > max_test_duration_s || elapsed_s > profile_duration_s) {
    stopTest("DURATION_COMPLETE");
    return;
  }
  if (fabsf(velocity) > max_velocity_rad_s) {
    latchFault("OVERSPEED");
    return;
  }
  if (angle < min_position_rad || angle > max_position_rad) {
    latchFault("POSITION_LIMIT");
    return;
  }

  if (fabsf(measured_iq_user) > max_current_a * 1.25f) {
    if (overcurrent_start_ms == 0) overcurrent_start_ms = now;
    if (now - overcurrent_start_ms >= OVERCURRENT_DEBOUNCE_MS) {
      latchFault("OVERCURRENT");
      return;
    }
  } else {
    overcurrent_start_ms = 0;
  }

  if (fabsf(user_iq_command_a) >= stall_current_a && fabsf(velocity) <= stall_velocity_rad_s) {
    if (stall_start_ms == 0) stall_start_ms = now;
    if ((now - stall_start_ms) / 1000.0f >= stall_time_s) {
      latchFault("STALL");
      return;
    }
  } else {
    stall_start_ms = 0;
  }

  if (consecutive_bad_magnet >= 3) latchFault("ENCODER_MAGNET", magnet_status);
}

void sendHello() {
  Serial.print("HELLO,MKS_MOTOR_BENCH,BENCH,2.0.0,");
  Serial.print(SERIAL_BAUD);
  Serial.println(",TORQUE;VELOCITY;POSITION;HOLD;RAMP;SINE;CURRENT_FOC;WATCHDOG;ESTOP;CSV");
}

void sendStatus() {
  Serial.print("STATUS,BENCH,"); Serial.print(stateName()); Serial.print(',');
  Serial.print(armed ? 1 : 0); Serial.print(','); Serial.print(running ? 1 : 0); Serial.print(',');
  Serial.print(foc_ready ? 1 : 0); Serial.print(','); Serial.print(modeName()); Serial.print(',');
  Serial.print(profileName()); Serial.print(','); Serial.print(fault_code); Serial.print(',');
  Serial.print("supply="); Serial.print(supply_voltage_v, 3);
  Serial.print(";vlimit="); Serial.print(driver_voltage_limit_v, 3);
  Serial.print(";align="); Serial.print(alignment_voltage_v, 3);
  Serial.print(";imax="); Serial.print(max_current_a, 3);
  Serial.print(";vmax="); Serial.print(max_velocity_rad_s, 3);
  Serial.print(";pp="); Serial.print(MOTOR_POLE_PAIRS);
  Serial.print(";direction="); Serial.print(direction_sign);
  Serial.print(";kt="); Serial.println(torque_constant_nm_a, 6);
}

void publishTelemetry() {
  PhaseCurrent_s phase = {NAN, NAN, NAN};
  if (foc_ready) phase = current_sense.getPhaseCurrents();
  const float angle = relativeAngleRad();
  const float velocity = relativeVelocityRadS();
  const float iq_user = foc_ready ? static_cast<float>(direction_sign) * motor.current.q : NAN;
  const float id = foc_ready ? motor.current.d : NAN;
  const float estimated_torque = (torque_constant_nm_a > 0.0f && isfinite(iq_user))
      ? torque_constant_nm_a * iq_user : NAN;
  const float elapsed_s = running ? (millis() - test_start_ms) / 1000.0f : 0.0f;

  Serial.print("TEL,BENCH,");
  Serial.print(sample_index++); Serial.print(',');
  Serial.print(millis()); Serial.print(',');
  Serial.print(stateName()); Serial.print(',');
  Serial.print(modeName()); Serial.print(',');
  Serial.print(profileName()); Serial.print(',');
  Serial.print(armed ? 1 : 0); Serial.print(',');
  Serial.print(running ? 1 : 0); Serial.print(',');
  Serial.print(foc_ready ? 1 : 0); Serial.print(',');
  printFloat(Serial, angle); Serial.print(',');
  printFloat(Serial, angle * 57.2957795f); Serial.print(',');
  printFloat(Serial, velocity); Serial.print(',');
  printFloat(Serial, user_target); Serial.print(',');
  printFloat(Serial, generated_target); Serial.print(',');
  printFloat(Serial, user_iq_command_a); Serial.print(',');
  printFloat(Serial, iq_user); Serial.print(',');
  printFloat(Serial, id); Serial.print(',');
  printFloat(Serial, phase.a); Serial.print(',');
  printFloat(Serial, phase.b); Serial.print(',');
  printFloat(Serial, phase.c); Serial.print(',');
  printFloat(Serial, estimated_torque); Serial.print(',');
  printFloat(Serial, max_current_a); Serial.print(',');
  printFloat(Serial, max_velocity_rad_s); Serial.print(',');
  printFloat(Serial, min_position_rad); Serial.print(',');
  printFloat(Serial, max_position_rad); Serial.print(',');
  Serial.print(magnet_status); Serial.print(',');
  Serial.print(fault_code); Serial.print(',');
  Serial.print(foc_ready ? motor.loopfoc_time_us : 0); Serial.print(',');
  printFloat(Serial, elapsed_s);
  Serial.println();
}

bool requireStopped(const ParsedCommand& cmd) {
  if (running) {
    sendNack(cmd.id, "STOP_TEST_FIRST");
    return false;
  }
  return true;
}

void processCommand(ParsedCommand& cmd) {
  last_host_contact_ms = millis();

  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello(); sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STATUS") == 0) {
    sendStatus(); sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0) {
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true; sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false; sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "INIT_FOC") == 0) {
    if (initializeFocOnce()) sendAck(cmd.id, cmd.verb, "READY_DISABLED");
    else sendNack(cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "ARM") == 0) {
    if (estop_latched) sendNack(cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (strcmp(fault_code, "NONE") != 0) sendNack(cmd.id, fault_code);
    else if (!foc_ready) sendNack(cmd.id, "FOC_NOT_READY");
    else {
      stopTest();
      motor.enable();
      armed = true;
      last_host_contact_ms = millis();
      sendAck(cmd.id, cmd.verb, "TARGET_ZERO");
      sendEvent("INFO", "MOTOR_ARMED", "TARGET_ZERO");
    }
  } else if (strcmp(cmd.verb, "START_TEST") == 0) {
    if (!armed) sendNack(cmd.id, "ARM_FIRST");
    else if (strcmp(fault_code, "NONE") != 0) sendNack(cmd.id, fault_code);
    else {
      position_pid.reset(); velocity_pid.reset();
      user_iq_command_a = 0.0f; physical_iq_command_a = 0.0f;
      test_start_ms = millis(); stall_start_ms = 0; overcurrent_start_ms = 0;
      running = true;
      sendAck(cmd.id, cmd.verb, "RUNNING");
      sendEvent("INFO", "TEST_STARTED", modeName());
    }
  } else if (strcmp(cmd.verb, "STOP_TEST") == 0) {
    stopTest("HOST_COMMAND"); sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "DISARM") == 0 || strcmp(cmd.verb, "DISABLE") == 0) {
    disarmMotor("HOST_COMMAND"); sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    disarmMotor("ESTOP"); estop_latched = true; fault_code = "ESTOP_LATCHED";
    sendAck(cmd.id, cmd.verb, "REBOOT_REQUIRED");
  } else if (strcmp(cmd.verb, "CLEAR_FAULT") == 0) {
    if (estop_latched) sendNack(cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (armed || running) sendNack(cmd.id, "DISARM_FIRST");
    else {
      fault_code = "NONE"; consecutive_bad_magnet = 0; stall_start_ms = 0; overcurrent_start_ms = 0;
      sendAck(cmd.id, cmd.verb, "CLEARED");
    }
  } else if (strcmp(cmd.verb, "SET_ZERO") == 0) {
    if (!requireStopped(cmd)) return;
    sensor.update();
    zero_offset_raw_rad = foc_ready ? motor.shaft_angle : sensor.getAngle();
    sendAck(cmd.id, cmd.verb, "ANGLE_ZEROED");
  } else if (strcmp(cmd.verb, "SET_MODE") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 1) sendNack(cmd.id, "MISSING_MODE");
    else if (strcmp(cmd.args[0], "TORQUE") == 0) control_mode = ControlMode::TORQUE;
    else if (strcmp(cmd.args[0], "VELOCITY") == 0) control_mode = ControlMode::VELOCITY;
    else if (strcmp(cmd.args[0], "POSITION") == 0) control_mode = ControlMode::POSITION;
    else { sendNack(cmd.id, "INVALID_MODE"); return; }
    sendAck(cmd.id, cmd.verb, modeName());
  } else if (strcmp(cmd.verb, "SET_TARGET") == 0) {
    if (!requireStopped(cmd)) return;
    float value = 0.0f;
    if (cmd.arg_count < 1 || !parseFloat(cmd.args[0], value)) sendNack(cmd.id, "INVALID_TARGET");
    else {
      if (control_mode == ControlMode::TORQUE) value = clampFloat(value, -max_current_a, max_current_a);
      else if (control_mode == ControlMode::VELOCITY) value = clampFloat(value, -max_velocity_rad_s, max_velocity_rad_s);
      else value = clampFloat(value, min_position_rad, max_position_rad);
      user_target = value; profile_kind = ProfileKind::HOLD; profile_p1 = value;
      sendAck(cmd.id, cmd.verb, "SET");
    }
  } else if (strcmp(cmd.verb, "SET_PROFILE") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 5) { sendNack(cmd.id, "PROFILE_REQUIRES_5_ARGS"); return; }
    float p1, p2, p3, duration;
    if (!parseFloat(cmd.args[1], p1) || !parseFloat(cmd.args[2], p2) ||
        !parseFloat(cmd.args[3], p3) || !parseFloat(cmd.args[4], duration)) {
      sendNack(cmd.id, "INVALID_PROFILE"); return;
    }
    if (strcmp(cmd.args[0], "HOLD") == 0) profile_kind = ProfileKind::HOLD;
    else if (strcmp(cmd.args[0], "RAMP") == 0) profile_kind = ProfileKind::RAMP;
    else if (strcmp(cmd.args[0], "SINE") == 0) profile_kind = ProfileKind::SINE;
    else { sendNack(cmd.id, "INVALID_PROFILE_KIND"); return; }
    profile_p1 = p1; profile_p2 = p2; profile_p3 = p3;
    profile_duration_s = clampFloat(duration, 0.1f, max_test_duration_s);
    user_target = p1;
    sendAck(cmd.id, cmd.verb, profileName());
  } else if (strcmp(cmd.verb, "SET_LIMITS") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 9) { sendNack(cmd.id, "LIMITS_REQUIRE_9_ARGS"); return; }
    float values[9];
    for (int i = 0; i < 9; ++i) {
      if (!parseFloat(cmd.args[i], values[i])) { sendNack(cmd.id, "INVALID_LIMITS"); return; }
    }
    max_current_a = clampFloat(values[0], 0.05f, 5.0f);
    max_velocity_rad_s = clampFloat(values[1], 0.1f, 100.0f);
    min_position_rad = clampFloat(values[2], -1000.0f, 1000.0f);
    max_position_rad = clampFloat(values[3], -1000.0f, 1000.0f);
    max_test_duration_s = clampFloat(values[4], 0.1f, 120.0f);
    stall_current_a = clampFloat(values[5], 0.01f, max_current_a);
    stall_velocity_rad_s = clampFloat(values[6], 0.001f, 10.0f);
    stall_time_s = clampFloat(values[7], 0.05f, 10.0f);
    current_slew_a_s = clampFloat(values[8], 0.0f, 100.0f);
    if (min_position_rad >= max_position_rad) { sendNack(cmd.id, "POSITION_RANGE_INVALID"); return; }
    updatePidLimits();
    sendAck(cmd.id, cmd.verb, "UPDATED");
  } else if (strcmp(cmd.verb, "SET_POWER") == 0) {
    if (init_attempted) { sendNack(cmd.id, "REBOOT_TO_CHANGE_POWER"); return; }
    float supply, limit, align;
    if (cmd.arg_count < 3 || !parseFloat(cmd.args[0], supply) ||
        !parseFloat(cmd.args[1], limit) || !parseFloat(cmd.args[2], align)) {
      sendNack(cmd.id, "INVALID_POWER"); return;
    }
    supply_voltage_v = clampFloat(supply, 8.0f, 30.0f);
    driver_voltage_limit_v = clampFloat(limit, 0.5f, fminf(12.0f, supply_voltage_v));
    alignment_voltage_v = clampFloat(align, 0.5f, driver_voltage_limit_v);
    sendAck(cmd.id, cmd.verb, "UPDATED");
  } else if (strcmp(cmd.verb, "SET_CURRENT_PI") == 0) {
    if (!requireStopped(cmd)) return;
    float p, i;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], p) || !parseFloat(cmd.args[1], i)) {
      sendNack(cmd.id, "INVALID_CURRENT_PI"); return;
    }
    current_p = clampFloat(p, 0.0f, 20.0f); current_i = clampFloat(i, 0.0f, 2000.0f);
    motor.PID_current_q.P = current_p; motor.PID_current_q.I = current_i;
    motor.PID_current_d.P = current_p; motor.PID_current_d.I = current_i;
    sendAck(cmd.id, cmd.verb, "UPDATED");
  } else if (strcmp(cmd.verb, "SET_OUTER_PID") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 7) { sendNack(cmd.id, "PID_REQUIRES_7_ARGS"); return; }
    float v[6];
    for (int i = 0; i < 6; ++i) if (!parseFloat(cmd.args[i + 1], v[i])) { sendNack(cmd.id, "INVALID_PID"); return; }
    BenchPidConfig config{v[0], v[1], v[2], max_current_a, v[3], v[4], v[5]};
    if (strcmp(cmd.args[0], "POSITION") == 0) { position_pid_config = config; position_pid.configure(config); }
    else if (strcmp(cmd.args[0], "VELOCITY") == 0) { velocity_pid_config = config; velocity_pid.configure(config); }
    else { sendNack(cmd.id, "INVALID_PID_MODE"); return; }
    sendAck(cmd.id, cmd.verb, "UPDATED");
  } else if (strcmp(cmd.verb, "SET_MOTOR") == 0) {
    if (!requireStopped(cmd)) return;
    float kt; int sign;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], kt) || !parseInt(cmd.args[1], sign)) {
      sendNack(cmd.id, "INVALID_MOTOR_CONFIG"); return;
    }
    torque_constant_nm_a = clampFloat(kt, 0.0f, 10.0f);
    direction_sign = sign < 0 ? -1 : 1;
    sendAck(cmd.id, cmd.verb, "UPDATED");
  } else {
    sendNack(cmd.id, "UNKNOWN_COMMAND");
  }
}

}  // namespace

void setup() {
  pinMode(M0_ENABLE, OUTPUT);
  pinMode(M1_ENABLE, OUTPUT);
  digitalWrite(M0_ENABLE, LOW);
  digitalWrite(M1_ENABLE, LOW);
  analogReadResolution(12);

  Serial.begin(SERIAL_BAUD);
  delay(300);

  encoder_bus.begin(M0_SDA, M0_SCL, 400000UL);
  sensor.init(&encoder_bus);
  sensor.update();
  zero_offset_raw_rad = sensor.getAngle();
  if (!readAs5600Status()) magnet_status = "I2C_ERROR";

  position_pid.configure(position_pid_config);
  velocity_pid.configure(velocity_pid_config);
  last_host_contact_ms = millis();
  sendHello();
  sendEvent("INFO", "BOOT_SAFE", "M0_DISABLED;M1_DISABLED;TARGET_ZERO");
}

void loop() {
  char* line = nullptr;
  while (line_reader.poll(Serial, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) processCommand(cmd);
    else sendEvent("WARN", "BAD_COMMAND");
  }
  if (line_reader.takeOverflowFlag()) sendEvent("WARN", "RX_OVERFLOW");

  const uint32_t now_ms = millis();
  if (armed && now_ms - last_host_contact_ms > HOST_TIMEOUT_MS) {
    latchFault("HOST_TIMEOUT");
  }

  if (foc_ready && armed) {
    motor.loopFOC();
    const uint32_t now_us = micros();
    if (now_us - last_outer_control_us >= OUTER_CONTROL_PERIOD_US) {
      const float dt_s = last_outer_control_us == 0 ? 0.001f : (now_us - last_outer_control_us) * 1.0e-6f;
      last_outer_control_us = now_us;
      updateOuterControl(dt_s);
    }
    motor.move(physical_iq_command_a);
  } else {
    sensor.update();
  }

  if (now_ms - last_magnet_check_ms >= MAGNET_CHECK_PERIOD_MS) {
    last_magnet_check_ms = now_ms;
    if (!readAs5600Status()) {
      magnet_status = "I2C_ERROR";
      if (consecutive_bad_magnet < 255) ++consecutive_bad_magnet;
    } else if (strcmp(magnet_status, "OK") != 0) {
      if (consecutive_bad_magnet < 255) ++consecutive_bad_magnet;
    } else {
      consecutive_bad_magnet = 0;
    }
  }

  runSafetyChecks();

  if (telemetry_enabled && now_ms - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now_ms;
    publishTelemetry();
  }
}
