#include <Arduino.h>
#include <math.h>

#include "BenchPid.h"
#include "master_common.h"

using namespace masterproto;

namespace {

constexpr uint32_t PC_BAUD = 115200;
constexpr uint32_t NODE_BAUD = 230400;
constexpr uint32_t CONTROL_PERIOD_US = 10000;     // 100 Hz: close to final thesis control path
constexpr uint32_t PC_TELEMETRY_PERIOD_MS = 20;  // 50 Hz GUI/log stream
constexpr uint32_t NODE_LINK_TIMEOUT_MS = 300;
constexpr uint32_t NODE_REDISCOVERY_TIMEOUT_MS = 1000;
constexpr uint32_t HOST_TIMEOUT_MS = 1000;
constexpr uint32_t NODE_HEARTBEAT_MS = 100;
constexpr uint32_t NODE_DISCOVERY_MS = 500;
constexpr float TWO_PI_F = 6.28318530718f;
constexpr uint32_t INTERNAL_ID_BASE = 1000000UL;

LineReader gui_reader;
LineReader node_reader;
BenchPid position_pid;
BenchPid velocity_pid;

struct NodeSnapshot {
  bool hello = false;
  bool ready = false;
  bool calibrated = false;
  bool armed = false;
  uint32_t sample_index = 0;
  uint32_t node_ms = 0;
  const char* state = "OFFLINE";
  const char* encoder_health = "UNKNOWN";
  const char* fault = "NONE";
  float angle_rad = NAN;
  float velocity_rad_s = NAN;
  float iq_command_a = NAN;
  float iq_measured_a = NAN;
  float id_a = NAN;
  float ia_a = NAN;
  float ib_a = NAN;
  float ic_a = NAN;
  uint32_t loop_us = 0;
  uint32_t last_command_seq = 0;
  uint32_t last_rx_ms = 0;
};

NodeSnapshot node;
char node_state[24] = "OFFLINE";
char node_encoder_health[24] = "UNKNOWN";
char node_fault[32] = "NONE";

bool telemetry_enabled = false;
bool running = false;
bool master_estop_latched = false;
const char* master_fault = "NONE";

float supply_voltage_v = 24.0f;
float driver_voltage_limit_v = 3.0f;
float alignment_voltage_v = 1.5f;
float motor_current_rating_a = 1.4f;
float max_current_a = 0.50f;
float max_velocity_rad_s = 12.0f;
float min_position_rad = -3.14159f;
float max_position_rad = 3.14159f;
float max_test_duration_s = 10.0f;
float stall_current_a = 0.25f;
float stall_velocity_rad_s = 0.08f;
float stall_time_s = 0.60f;
float current_slew_a_s = 2.0f;
float torque_constant_nm_a = 0.0f;
int direction_sign = 1;
int hardware_enable_output_pin = -1;
int hardware_enable_active_level = 1;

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
float iq_command_a = 0.0f;

uint32_t sample_index = 0;
uint32_t command_sequence = 0;
uint32_t internal_id = INTERNAL_ID_BASE;
uint32_t last_host_contact_ms = 0;
uint32_t last_control_us = 0;
uint32_t last_pc_telemetry_ms = 0;
uint32_t last_node_heartbeat_ms = 0;
uint32_t last_node_discovery_ms = 0;
uint32_t test_start_ms = 0;
uint32_t stall_start_ms = 0;

void copyToken(char* destination, size_t size, const char* source) {
  if (size == 0) return;
  if (source == nullptr) source = "";
  strncpy(destination, source, size - 1);
  destination[size - 1] = '\0';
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

void setHardwareEnable(bool enabled) {
  if (hardware_enable_output_pin < 0) return;
  const int active = hardware_enable_active_level ? HIGH : LOW;
  digitalWrite(hardware_enable_output_pin, enabled ? active : !active);
}

void configureHardwareEnableOutput(int pin, int active_level) {
  if (hardware_enable_output_pin >= 0) {
    setHardwareEnable(false);
    pinMode(hardware_enable_output_pin, INPUT);
  }
  hardware_enable_output_pin = pin;
  hardware_enable_active_level = active_level ? 1 : 0;
  if (hardware_enable_output_pin >= 0) {
    pinMode(hardware_enable_output_pin, OUTPUT);
    setHardwareEnable(false);
  }
}

bool nodeLinkHealthy() {
  return node.hello && node.last_rx_ms != 0 && (millis() - node.last_rx_ms) <= NODE_LINK_TIMEOUT_MS;
}

const char* masterStateName() {
  if (master_estop_latched) return "ESTOP";
  if (strcmp(master_fault, "NONE") != 0) return "FAULT";
  if (!nodeLinkHealthy()) return "NODE_OFFLINE";
  if (!node.calibrated) return "NEEDS_CAL";
  if (!node.ready) return "NODE_NOT_READY";
  if (running) return "RUNNING";
  if (node.armed) return "ARMED";
  return "READY_DISABLED";
}

float clampSymmetric(float value, float limit) {
  return clampFloat(value, -fabsf(limit), fabsf(limit));
}

float slewLimit(float desired, float previous, float rate, float dt_s) {
  if (rate <= 0.0f) return desired;
  const float step = rate * dt_s;
  return previous + clampFloat(desired - previous, -step, step);
}

float profileTarget(float elapsed_s) {
  float value = 0.0f;
  switch (profile_kind) {
    case ProfileKind::HOLD:
      value = profile_p1;
      break;
    case ProfileKind::RAMP: {
      const float ramp_s = fmaxf(0.01f, profile_p3);
      const float u = clampFloat(elapsed_s / ramp_s, 0.0f, 1.0f);
      value = profile_p1 + (profile_p2 - profile_p1) * u;
      break;
    }
    case ProfileKind::SINE:
      value = profile_p1 + profile_p2 * sinf(TWO_PI_F * fmaxf(0.01f, profile_p3) * elapsed_s);
      break;
  }
  if (control_mode == ControlMode::TORQUE) return clampSymmetric(value, max_current_a);
  if (control_mode == ControlMode::VELOCITY) return clampSymmetric(value, max_velocity_rad_s);
  return clampFloat(value, min_position_rad, max_position_rad);
}

void sendNode(long id, const char* verb) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(','); Serial1.println(verb);
}

template <typename T1>
void sendNode(long id, const char* verb, T1 a1) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(','); Serial1.print(verb);
  Serial1.print(','); Serial1.print(a1); Serial1.println();
}

template <typename T1, typename T2>
void sendNode(long id, const char* verb, T1 a1, T2 a2) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(','); Serial1.print(verb);
  Serial1.print(','); Serial1.print(a1); Serial1.print(','); Serial1.print(a2); Serial1.println();
}

template <typename T1, typename T2, typename T3>
void sendNode(long id, const char* verb, T1 a1, T2 a2, T3 a3) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(','); Serial1.print(verb);
  Serial1.print(','); Serial1.print(a1); Serial1.print(','); Serial1.print(a2);
  Serial1.print(','); Serial1.print(a3); Serial1.println();
}

void sendNodeHardLimits(long id) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(",SET_HARD_LIMITS,");
  Serial1.print(max_current_a, 6); Serial1.print(',');
  Serial1.print(max_velocity_rad_s, 6); Serial1.print(',');
  Serial1.print(min_position_rad, 6); Serial1.print(',');
  Serial1.print(max_position_rad, 6); Serial1.print(',');
  Serial1.println(current_slew_a_s, 6);
}

void sendNodePower(long id) {
  Serial1.print("MKS_CMD,"); Serial1.print(id); Serial1.print(",SET_POWER,");
  Serial1.print(supply_voltage_v, 6); Serial1.print(',');
  Serial1.print(driver_voltage_limit_v, 6); Serial1.print(',');
  Serial1.println(alignment_voltage_v, 6);
}

void sendNodeSetpoint(float iq) {
  ++command_sequence;
  Serial1.print("MKS_CMD,0,SET_IQ,");
  Serial1.print(command_sequence); Serial1.print(',');
  Serial1.println(iq, 6);
}

void stopTest(const char* reason = nullptr) {
  running = false;
  generated_target = 0.0f;
  iq_command_a = 0.0f;
  position_pid.reset();
  velocity_pid.reset();
  stall_start_ms = 0;
  sendNodeSetpoint(0.0f);
  if (reason != nullptr) sendEvent("INFO", "TEST_STOPPED", reason);
}

void requestNodeDisarm() {
  setHardwareEnable(false);
  sendNode(static_cast<long>(internal_id++), "DISARM");
}

void latchMasterFault(const char* code, const char* detail = nullptr) {
  if (strcmp(master_fault, "NONE") != 0 || master_estop_latched) return;
  master_fault = code;
  stopTest();
  requestNodeDisarm();
  sendEvent("ERROR", code, detail);
}

void updatePidLimits() {
  position_pid_config.output_limit = max_current_a;
  velocity_pid_config.output_limit = max_current_a;
  position_pid.configure(position_pid_config);
  velocity_pid.configure(velocity_pid_config);
}

void sendHello() {
  Serial.print("HELLO,UNOR4_MKS_MASTER_BENCH,MASTER,4.0.0,");
  Serial.print(PC_BAUD);
  Serial.println(",UNOR4_MASTER;MKS_SLAVE;ONE_TIME_CAL;TORQUE;VELOCITY;POSITION;HOLD;RAMP;SINE;WATCHDOG;ESTOP;CSV;24V_CONFIG;UART_PIN_CONFIG;MULTI_GUI");
}

void sendStatus() {
  const uint32_t link_age = node.last_rx_ms == 0 ? 999999UL : millis() - node.last_rx_ms;
  Serial.print("STATUS,MASTER,"); Serial.print(masterStateName()); Serial.print(',');
  Serial.print(node.armed ? 1 : 0); Serial.print(',');
  Serial.print(running ? 1 : 0); Serial.print(',');
  Serial.print(node.ready ? 1 : 0); Serial.print(',');
  Serial.print(node.calibrated ? 1 : 0); Serial.print(',');
  Serial.print(modeName()); Serial.print(',');
  Serial.print(profileName()); Serial.print(',');
  Serial.print(master_fault); Serial.print(',');
  Serial.print(node_fault); Serial.print(',');
  Serial.print("link_ms="); Serial.print(link_age);
  Serial.print(";node_state="); Serial.print(node_state);
  Serial.print(";seq="); Serial.println(command_sequence);
}

void publishTelemetry() {
  const uint32_t link_age = node.last_rx_ms == 0 ? 999999UL : millis() - node.last_rx_ms;
  const float estimated_torque = torque_constant_nm_a > 0.0f && isfinite(node.iq_measured_a)
      ? torque_constant_nm_a * node.iq_measured_a : NAN;
  const float elapsed_s = running ? (millis() - test_start_ms) / 1000.0f : 0.0f;

  Serial.print("TEL,CHAIN,");
  Serial.print(sample_index++); Serial.print(',');
  Serial.print(millis()); Serial.print(',');
  Serial.print(masterStateName()); Serial.print(',');
  Serial.print(node_state); Serial.print(',');
  Serial.print(modeName()); Serial.print(',');
  Serial.print(profileName()); Serial.print(',');
  Serial.print(node.armed ? 1 : 0); Serial.print(',');
  Serial.print(running ? 1 : 0); Serial.print(',');
  Serial.print(node.ready ? 1 : 0); Serial.print(',');
  Serial.print(node.calibrated ? 1 : 0); Serial.print(',');
  printFloat(Serial, node.angle_rad); Serial.print(',');
  printFloat(Serial, node.angle_rad * 57.2957795f); Serial.print(',');
  printFloat(Serial, node.velocity_rad_s); Serial.print(',');
  printFloat(Serial, user_target); Serial.print(',');
  printFloat(Serial, generated_target); Serial.print(',');
  printFloat(Serial, iq_command_a); Serial.print(',');
  printFloat(Serial, node.iq_measured_a); Serial.print(',');
  printFloat(Serial, node.id_a); Serial.print(',');
  printFloat(Serial, node.ia_a); Serial.print(',');
  printFloat(Serial, node.ib_a); Serial.print(',');
  printFloat(Serial, node.ic_a); Serial.print(',');
  printFloat(Serial, estimated_torque); Serial.print(',');
  printFloat(Serial, max_current_a); Serial.print(',');
  printFloat(Serial, max_velocity_rad_s); Serial.print(',');
  printFloat(Serial, min_position_rad); Serial.print(',');
  printFloat(Serial, max_position_rad); Serial.print(',');
  Serial.print(node_encoder_health); Serial.print(',');
  Serial.print(master_fault); Serial.print(',');
  Serial.print(node_fault); Serial.print(',');
  Serial.print(link_age); Serial.print(',');
  Serial.print(node.loop_us); Serial.print(',');
  printFloat(Serial, elapsed_s); Serial.print(',');
  Serial.print(command_sequence);
  Serial.println();
}

bool requireStopped(const ParsedCommand& cmd) {
  if (running) {
    sendNack(cmd.id, "STOP_TEST_FIRST");
    return false;
  }
  return true;
}

void forwardSimple(long id, const char* verb) {
  sendNode(id, verb);
}

void processGuiCommand(ParsedCommand& cmd) {
  last_host_contact_ms = millis();

  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello();
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STATUS") == 0) {
    sendStatus();
    sendNode(static_cast<long>(internal_id++), "GET_STATE");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0) {
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    sendNode(static_cast<long>(internal_id++), "START_TELEM");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    sendNode(static_cast<long>(internal_id++), "STOP_TELEM");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "CHECK_MKS") == 0 || strcmp(cmd.verb, "INIT_FOC") == 0) {
    sendNode(cmd.id, "GET_STATE");
  } else if (strcmp(cmd.verb, "CALIBRATE_MKS") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    sendNodePower(static_cast<long>(internal_id++));
    sendNodeHardLimits(static_cast<long>(internal_id++));
    sendNode(static_cast<long>(internal_id++), "SET_CURRENT_PI", current_p, current_i);
    sendNode(static_cast<long>(internal_id++), "SET_MOTOR", torque_constant_nm_a, direction_sign);
    delay(20);
    sendNode(cmd.id, "CALIBRATE");
  } else if (strcmp(cmd.verb, "ERASE_MKS_CAL") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    sendNode(cmd.id, "ERASE_CAL");
  } else if (strcmp(cmd.verb, "SAVE_MKS_CONFIG") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    sendNode(cmd.id, "SAVE_CONFIG");
  } else if (strcmp(cmd.verb, "ARM") == 0) {
    if (master_estop_latched) sendNack(cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (strcmp(master_fault, "NONE") != 0) sendNack(cmd.id, master_fault);
    else if (!node.hello) sendNack(cmd.id, "NODE_OFFLINE");
    else if (!node.calibrated) sendNack(cmd.id, "CALIBRATE_MKS_FIRST");
    else if (!node.ready) sendNack(cmd.id, "NODE_NOT_READY");
    else {
      stopTest();
      setHardwareEnable(true);
      delay(2);
      sendNode(cmd.id, "ARM");
    }
  } else if (strcmp(cmd.verb, "START_TEST") == 0) {
    if (!node.armed) sendNack(cmd.id, "ARM_FIRST");
    else if (!node.ready) sendNack(cmd.id, "NODE_NOT_READY");
    else if (strcmp(master_fault, "NONE") != 0) sendNack(cmd.id, master_fault);
    else if (strcmp(node_fault, "NONE") != 0) sendNack(cmd.id, node_fault);
    else {
      position_pid.reset();
      velocity_pid.reset();
      iq_command_a = 0.0f;
      test_start_ms = millis();
      stall_start_ms = 0;
      running = true;
      sendAck(cmd.id, cmd.verb, "RUNNING");
      sendEvent("INFO", "TEST_STARTED", modeName());
    }
  } else if (strcmp(cmd.verb, "STOP_TEST") == 0) {
    stopTest("HOST_COMMAND");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "DISARM") == 0 || strcmp(cmd.verb, "DISABLE") == 0) {
    stopTest();
    setHardwareEnable(false);
    sendNode(cmd.id, "DISARM");
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    running = false;
    iq_command_a = 0.0f;
    master_estop_latched = true;
    master_fault = "ESTOP_LATCHED";
    setHardwareEnable(false);
    sendNode(cmd.id, "ESTOP");
  } else if (strcmp(cmd.verb, "CLEAR_FAULT") == 0) {
    if (master_estop_latched) sendNack(cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (node.armed || running) sendNack(cmd.id, "DISARM_FIRST");
    else {
      master_fault = "NONE";
      stall_start_ms = 0;
      sendNode(cmd.id, "CLEAR_FAULT");
    }
  } else if (strcmp(cmd.verb, "SET_ZERO") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    sendNode(cmd.id, "SET_ZERO");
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
      if (control_mode == ControlMode::TORQUE) value = clampSymmetric(value, max_current_a);
      else if (control_mode == ControlMode::VELOCITY) value = clampSymmetric(value, max_velocity_rad_s);
      else value = clampFloat(value, min_position_rad, max_position_rad);
      user_target = value;
      profile_kind = ProfileKind::HOLD;
      profile_p1 = value;
      sendAck(cmd.id, cmd.verb, "SET");
    }
  } else if (strcmp(cmd.verb, "SET_PROFILE") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 5) { sendNack(cmd.id, "PROFILE_REQUIRES_5_ARGS"); return; }
    float p1 = 0.0f, p2 = 0.0f, p3 = 0.0f, duration = 0.0f;
    if (!parseFloat(cmd.args[1], p1) || !parseFloat(cmd.args[2], p2) ||
        !parseFloat(cmd.args[3], p3) || !parseFloat(cmd.args[4], duration)) {
      sendNack(cmd.id, "INVALID_PROFILE"); return;
    }
    if (strcmp(cmd.args[0], "HOLD") == 0) profile_kind = ProfileKind::HOLD;
    else if (strcmp(cmd.args[0], "RAMP") == 0) profile_kind = ProfileKind::RAMP;
    else if (strcmp(cmd.args[0], "SINE") == 0) profile_kind = ProfileKind::SINE;
    else { sendNack(cmd.id, "INVALID_PROFILE_KIND"); return; }
    profile_p1 = p1;
    profile_p2 = p2;
    profile_p3 = p3;
    profile_duration_s = clampFloat(duration, 0.1f, max_test_duration_s);
    user_target = p1;
    sendAck(cmd.id, cmd.verb, profileName());
  } else if (strcmp(cmd.verb, "SET_LIMITS") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    if (cmd.arg_count < 10) { sendNack(cmd.id, "LIMITS_REQUIRE_10_ARGS"); return; }
    float values[10];
    for (int i = 0; i < 10; ++i) {
      if (!parseFloat(cmd.args[i], values[i])) { sendNack(cmd.id, "INVALID_LIMITS"); return; }
    }
    const float new_min = clampFloat(values[2], -1000.0f, 1000.0f);
    const float new_max = clampFloat(values[3], -1000.0f, 1000.0f);
    if (new_min >= new_max) { sendNack(cmd.id, "POSITION_RANGE_INVALID"); return; }
    motor_current_rating_a = clampFloat(values[9], 0.05f, 6.0f);
    max_current_a = clampFloat(values[0], 0.02f, fminf(motor_current_rating_a, 6.0f));
    max_velocity_rad_s = clampFloat(values[1], 0.1f, 1000.0f);
    min_position_rad = new_min;
    max_position_rad = new_max;
    max_test_duration_s = clampFloat(values[4], 0.1f, 120.0f);
    stall_current_a = clampFloat(values[5], 0.01f, max_current_a);
    stall_velocity_rad_s = clampFloat(values[6], 0.001f, 10.0f);
    stall_time_s = clampFloat(values[7], 0.05f, 10.0f);
    current_slew_a_s = clampFloat(values[8], 0.0f, 100.0f);
    updatePidLimits();
    sendNodeHardLimits(cmd.id);
  } else if (strcmp(cmd.verb, "SET_HW_ENABLE") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    int master_pin = -1, node_pin = -1, active_level = 1;
    if (cmd.arg_count < 3 || !parseInt(cmd.args[0], master_pin) ||
        !parseInt(cmd.args[1], node_pin) || !parseInt(cmd.args[2], active_level)) {
      sendNack(cmd.id, "INVALID_HW_ENABLE");
      return;
    }
    if (master_pin == 0 || master_pin == 1) {
      sendNack(cmd.id, "D0_D1_RESERVED_FOR_UART");
      return;
    }
    configureHardwareEnableOutput(master_pin, active_level);
    sendNode(cmd.id, "SET_HW_ENABLE", node_pin, active_level ? 1 : 0);
  } else if (strcmp(cmd.verb, "SET_UART_PINS") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    int rx_pin = -1, tx_pin = -1;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], rx_pin) || !parseInt(cmd.args[1], tx_pin)) {
      sendNack(cmd.id, "INVALID_UART_PINS");
      return;
    }
    sendNode(cmd.id, "SET_UART_PINS", rx_pin, tx_pin);
  } else if (strcmp(cmd.verb, "GET_MKS_CONFIG") == 0) {
    sendNode(cmd.id, "GET_CONFIG");
  } else if (strcmp(cmd.verb, "SET_POWER") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    float supply = 0.0f, limit = 0.0f, align = 0.0f;
    if (cmd.arg_count < 3 || !parseFloat(cmd.args[0], supply) ||
        !parseFloat(cmd.args[1], limit) || !parseFloat(cmd.args[2], align)) {
      sendNack(cmd.id, "INVALID_POWER"); return;
    }
    supply_voltage_v = clampFloat(supply, 12.0f, 24.0f);
    driver_voltage_limit_v = clampFloat(limit, 0.2f, supply_voltage_v);
    alignment_voltage_v = clampFloat(align, 0.2f, driver_voltage_limit_v);
    sendNodePower(cmd.id);
  } else if (strcmp(cmd.verb, "SET_CURRENT_PI") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    float p = 0.0f, i = 0.0f;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], p) || !parseFloat(cmd.args[1], i)) {
      sendNack(cmd.id, "INVALID_CURRENT_PI"); return;
    }
    current_p = clampFloat(p, 0.0f, 20.0f);
    current_i = clampFloat(i, 0.0f, 2000.0f);
    sendNode(cmd.id, "SET_CURRENT_PI", current_p, current_i);
  } else if (strcmp(cmd.verb, "SET_OUTER_PID") == 0) {
    if (!requireStopped(cmd)) return;
    if (cmd.arg_count < 7) { sendNack(cmd.id, "PID_REQUIRES_7_ARGS"); return; }
    float v[6];
    for (int i = 0; i < 6; ++i) {
      if (!parseFloat(cmd.args[i + 1], v[i])) { sendNack(cmd.id, "INVALID_PID"); return; }
    }
    BenchPidConfig config{v[0], v[1], v[2], max_current_a, v[3], v[4], v[5]};
    if (strcmp(cmd.args[0], "POSITION") == 0) {
      position_pid_config = config;
      position_pid.configure(config);
    } else if (strcmp(cmd.args[0], "VELOCITY") == 0) {
      velocity_pid_config = config;
      velocity_pid.configure(config);
    } else {
      sendNack(cmd.id, "INVALID_PID_MODE"); return;
    }
    sendAck(cmd.id, cmd.verb, "UPDATED_ON_MASTER");
  } else if (strcmp(cmd.verb, "SET_MOTOR") == 0) {
    if (!requireStopped(cmd) || node.armed) {
      if (node.armed) sendNack(cmd.id, "DISARM_FIRST");
      return;
    }
    float kt = 0.0f;
    int sign = 1;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], kt) || !parseInt(cmd.args[1], sign)) {
      sendNack(cmd.id, "INVALID_MOTOR_CONFIG"); return;
    }
    torque_constant_nm_a = clampFloat(kt, 0.0f, 10.0f);
    direction_sign = sign < 0 ? -1 : 1;
    sendNode(cmd.id, "SET_MOTOR", torque_constant_nm_a, direction_sign);
  } else {
    sendNack(cmd.id, "UNKNOWN_COMMAND");
  }
}

void forwardNodeAck(char* save) {
  char* id_token = strtok_r(nullptr, ",", &save);
  char* verb = strtok_r(nullptr, ",", &save);
  char* detail = strtok_r(nullptr, "\r\n", &save);
  if (id_token == nullptr || verb == nullptr) return;
  const long id = strtol(id_token, nullptr, 10);

  if (strcmp(verb, "ARM") == 0) node.armed = true;
  else if (strcmp(verb, "DISARM") == 0 || strcmp(verb, "DISABLE") == 0) node.armed = false;
  else if (strcmp(verb, "CALIBRATE") == 0) { node.calibrated = true; node.ready = true; }
  else if (strcmp(verb, "ERASE_CAL") == 0) { node.calibrated = false; node.ready = false; }

  if (id < static_cast<long>(INTERNAL_ID_BASE) && id > 0) {
    Serial.print("ACK,"); Serial.print(id); Serial.print(','); Serial.print(verb);
    if (detail != nullptr && *detail != '\0') { Serial.print(','); Serial.print(detail); }
    Serial.println();
  }
}

void forwardNodeNack(char* save) {
  char* id_token = strtok_r(nullptr, ",", &save);
  char* reason = strtok_r(nullptr, "\r\n", &save);
  if (id_token == nullptr || reason == nullptr) return;
  const long id = strtol(id_token, nullptr, 10);
  if (id < static_cast<long>(INTERNAL_ID_BASE) && id > 0) {
    if (reason != nullptr && strstr(reason, "ARM") != nullptr) setHardwareEnable(false);
    Serial.print("NACK,"); Serial.print(id); Serial.print(','); Serial.println(reason);
  } else {
    sendEvent("WARN", "NODE_INTERNAL_NACK", reason);
  }
}

void processNodeLine(char* line) {
  node.last_rx_ms = millis();
  char* save = nullptr;
  char* kind = strtok_r(line, ",", &save);
  if (kind == nullptr) return;

  if (strcmp(kind, "MKS_ACK") == 0) {
    forwardNodeAck(save);
    return;
  }
  if (strcmp(kind, "MKS_NACK") == 0) {
    forwardNodeNack(save);
    return;
  }
  if (strcmp(kind, "MKS_HELLO") == 0) {
    node.hello = true;
    sendEvent("INFO", "MKS_NODE_FOUND", "UART_OK");
    return;
  }
  if (strcmp(kind, "MKS_EVENT") == 0) {
    char* level = strtok_r(nullptr, ",", &save);
    char* name = strtok_r(nullptr, ",", &save);
    char* detail = strtok_r(nullptr, "\r\n", &save);
    Serial.print("EVENT,"); Serial.print(level ? level : "INFO"); Serial.print(",NODE_");
    Serial.print(name ? name : "EVENT");
    if (detail != nullptr && *detail != '\0') { Serial.print(','); Serial.print(detail); }
    Serial.println();
    return;
  }
  if (strcmp(kind, "MKS_CONFIG") == 0) {
    Serial.print("CONFIG,MKS,");
    char* token = nullptr;
    bool first = true;
    while ((token = strtok_r(nullptr, ",", &save)) != nullptr) {
      if (!first) Serial.print(',');
      Serial.print(token);
      first = false;
    }
    Serial.println();
    return;
  }
  if (strcmp(kind, "MKS_STATE") == 0) {
    char* state = strtok_r(nullptr, ",", &save);
    char* ready = strtok_r(nullptr, ",", &save);
    char* calibrated = strtok_r(nullptr, ",", &save);
    char* armed = strtok_r(nullptr, ",", &save);
    char* fault = strtok_r(nullptr, ",", &save);
    if (state && ready && calibrated && armed && fault) {
      copyToken(node_state, sizeof(node_state), state);
      copyToken(node_fault, sizeof(node_fault), fault);
      node.state = node_state;
      node.fault = node_fault;
      node.ready = strcmp(ready, "1") == 0;
      node.calibrated = strcmp(calibrated, "1") == 0;
      node.armed = strcmp(armed, "1") == 0;
      node.hello = true;
    }
    return;
  }
  if (strcmp(kind, "MKS_TEL") == 0) {
    char* fields[18] = {nullptr};
    for (int i = 0; i < 18; ++i) fields[i] = strtok_r(nullptr, ",", &save);
    for (int i = 0; i < 18; ++i) if (fields[i] == nullptr) return;

    node.sample_index = static_cast<uint32_t>(strtoul(fields[0], nullptr, 10));
    node.node_ms = static_cast<uint32_t>(strtoul(fields[1], nullptr, 10));
    copyToken(node_state, sizeof(node_state), fields[2]);
    node.state = node_state;
    node.ready = strcmp(fields[3], "1") == 0;
    node.calibrated = strcmp(fields[4], "1") == 0;
    node.armed = strcmp(fields[5], "1") == 0;
    node.angle_rad = strtof(fields[6], nullptr);
    node.velocity_rad_s = strtof(fields[7], nullptr);
    node.iq_command_a = strtof(fields[8], nullptr);
    node.iq_measured_a = strtof(fields[9], nullptr);
    node.id_a = strtof(fields[10], nullptr);
    node.ia_a = strtof(fields[11], nullptr);
    node.ib_a = strtof(fields[12], nullptr);
    node.ic_a = strtof(fields[13], nullptr);
    copyToken(node_encoder_health, sizeof(node_encoder_health), fields[14]);
    copyToken(node_fault, sizeof(node_fault), fields[15]);
    node.encoder_health = node_encoder_health;
    node.fault = node_fault;
    node.loop_us = static_cast<uint32_t>(strtoul(fields[16], nullptr, 10));
    node.last_command_seq = static_cast<uint32_t>(strtoul(fields[17], nullptr, 10));
    node.hello = true;
    return;
  }
}

void updateOuterControl() {
  const uint32_t now_us = micros();
  if (now_us - last_control_us < CONTROL_PERIOD_US) return;
  const float dt_s = last_control_us == 0 ? 0.01f : (now_us - last_control_us) * 1.0e-6f;
  last_control_us = now_us;

  float desired_iq = 0.0f;
  if (running) {
    const float elapsed_s = (millis() - test_start_ms) / 1000.0f;
    generated_target = profileTarget(elapsed_s);
    if (control_mode == ControlMode::TORQUE) {
      generated_target = clampSymmetric(generated_target, max_current_a);
      desired_iq = generated_target;
    } else if (control_mode == ControlMode::VELOCITY) {
      generated_target = clampSymmetric(generated_target, max_velocity_rad_s);
      desired_iq = velocity_pid.update(generated_target - node.velocity_rad_s, dt_s);
    } else {
      generated_target = clampFloat(generated_target, min_position_rad, max_position_rad);
      desired_iq = position_pid.update(generated_target - node.angle_rad, dt_s);
    }
  } else {
    generated_target = 0.0f;
  }

  desired_iq = clampSymmetric(desired_iq, max_current_a);
  iq_command_a = slewLimit(desired_iq, iq_command_a, current_slew_a_s, dt_s);
  iq_command_a = clampSymmetric(iq_command_a, max_current_a);

  if (node.armed && node.ready) sendNodeSetpoint(iq_command_a);
}

void runMasterSafety() {
  const uint32_t now = millis();
  if (node.armed && now - last_host_contact_ms > HOST_TIMEOUT_MS) {
    latchMasterFault("HOST_TIMEOUT");
    return;
  }
  if (node.armed && (node.last_rx_ms == 0 || now - node.last_rx_ms > NODE_LINK_TIMEOUT_MS)) {
    latchMasterFault("NODE_LINK_TIMEOUT");
    return;
  }
  if (strcmp(node_fault, "NONE") != 0 && node.armed) {
    latchMasterFault("NODE_FAULT", node_fault);
    return;
  }
  if (!running) return;

  const float elapsed_s = (now - test_start_ms) / 1000.0f;
  if (elapsed_s > max_test_duration_s || elapsed_s > profile_duration_s) {
    stopTest("DURATION_COMPLETE");
    return;
  }
  if (fabsf(node.velocity_rad_s) > max_velocity_rad_s) {
    latchMasterFault("OVERSPEED");
    return;
  }
  if (node.angle_rad < min_position_rad || node.angle_rad > max_position_rad) {
    latchMasterFault("POSITION_LIMIT");
    return;
  }
  if (fabsf(iq_command_a) >= stall_current_a && fabsf(node.velocity_rad_s) <= stall_velocity_rad_s) {
    if (stall_start_ms == 0) stall_start_ms = now;
    if ((now - stall_start_ms) / 1000.0f >= stall_time_s) {
      latchMasterFault("STALL");
      return;
    }
  } else {
    stall_start_ms = 0;
  }
}

void serviceNodeDiscoveryAndHeartbeat() {
  const uint32_t now = millis();
  if (node.hello && node.last_rx_ms != 0 && now - node.last_rx_ms > NODE_LINK_TIMEOUT_MS) {
    node.hello = false;
    node.ready = false;
    node.armed = false;
    copyToken(node_state, sizeof(node_state), "OFFLINE");
  }
  if (!node.hello && now - last_node_discovery_ms >= NODE_DISCOVERY_MS) {
    last_node_discovery_ms = now;
    sendNode(static_cast<long>(internal_id++), "HELLO");
    sendNode(static_cast<long>(internal_id++), "START_TELEM");
    sendNode(static_cast<long>(internal_id++), "GET_STATE");
  }
  if (now - last_node_heartbeat_ms >= NODE_HEARTBEAT_MS) {
    last_node_heartbeat_ms = now;
    if (!node.armed) sendNode(0, "HEARTBEAT");
  }
}

}  // namespace

void setup() {
  Serial.begin(PC_BAUD);
  configureHardwareEnableOutput(-1, 1);
  Serial1.begin(NODE_BAUD);  // UNO R4 D0=RX, D1=TX
  delay(300);

  position_pid.configure(position_pid_config);
  velocity_pid.configure(velocity_pid_config);
  last_host_contact_ms = millis();

  sendHello();
  sendEvent("INFO", "BOOT_SAFE", "UNOR4_MASTER;NODE_TARGET_ZERO;WAITING_FOR_MKS");
}

void loop() {
  char* gui_line = nullptr;
  while (gui_reader.poll(Serial, gui_line)) {
    ParsedCommand cmd;
    if (parseGuiCommand(gui_line, cmd)) processGuiCommand(cmd);
    else sendEvent("WARN", "BAD_GUI_COMMAND");
  }
  if (gui_reader.takeOverflowFlag()) sendEvent("WARN", "GUI_RX_OVERFLOW");

  char* node_line = nullptr;
  while (node_reader.poll(Serial1, node_line)) {
    processNodeLine(node_line);
  }
  if (node_reader.takeOverflowFlag()) sendEvent("WARN", "NODE_RX_OVERFLOW");

  serviceNodeDiscoveryAndHeartbeat();
  updateOuterControl();
  runMasterSafety();

  const uint32_t now_ms = millis();
  if (telemetry_enabled && now_ms - last_pc_telemetry_ms >= PC_TELEMETRY_PERIOD_MS) {
    last_pc_telemetry_ms = now_ms;
    publishTelemetry();
  }
}
