SP32 DEV#include <Arduino.h>
#include <Preferences.h>
#include <SimpleFOC.h>
#include <Wire.h>

#include "CalibrationStore.h"
#include "node_common.h"

using namespace nodeproto;

namespace {

// MKS ESP32 FOC V1.0 — Motor 0 only.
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
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMPLIFIER_GAIN = 50.0f;

constexpr uint32_t NODE_BAUD = 230400;
constexpr uint32_t USB_BAUD = 115200;
constexpr uint32_t OWNER_WATCHDOG_MS = 300;
constexpr uint32_t OWNER_RELEASE_IDLE_MS = 1500;
constexpr uint32_t TELEMETRY_PERIOD_MS = 10;
constexpr uint32_t ENCODER_PROBE_PERIOD_MS = 250;
constexpr uint32_t OVERCURRENT_DEBOUNCE_MS = 100;
constexpr uint32_t CONTROL_PERIOD_US = 1000;

TwoWire encoder_bus(0);
HardwareSerial uart_serial(2);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, M0_ENABLE);
BLDCMotor motor(MOTOR_POLE_PAIRS);
InlineCurrentSense current_sense(SHUNT_OHM, AMPLIFIER_GAIN, CURRENT_A_PIN, CURRENT_B_PIN);
LineReader uart_reader;
LineReader usb_reader;
CalibrationStore calibration_store;
NodeCalibration config;

enum class CommandOwner { NONE, USB_DIRECT, UART_MASTER };
enum class RuntimeMode { NONE, VOLTAGE_FOC, CURRENT_FOC };
CommandOwner owner = CommandOwner::NONE;
RuntimeMode runtime_mode = RuntimeMode::NONE;
Print* reply_port = &Serial;

bool calibration_valid = false;
bool driver_ready = false;
bool current_sense_ready = false;
bool foc_ready = false;
bool init_attempted = false;
bool armed = false;
bool estop_latched = false;
bool telemetry_enabled = true;
const char* fault_code = "NONE";
const char* encoder_health = "UNKNOWN";
uint8_t consecutive_encoder_i2c_failures = 0;

float target_iq_user_a = 0.0f;
float applied_iq_user_a = 0.0f;
float target_voltage_user_v = 0.0f;
float zero_offset_raw_rad = 0.0f;
uint16_t raw_angle = 0;
uint32_t last_owner_contact_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t last_encoder_probe_ms = 0;
uint32_t last_control_us = 0;
uint32_t overcurrent_start_ms = 0;
uint32_t sample_index = 0;
uint32_t last_command_seq = 0;
uint32_t loopfoc_time_us = 0;

const char* ownerName() {
  if (owner == CommandOwner::USB_DIRECT) return "USB_DIRECT";
  if (owner == CommandOwner::UART_MASTER) return "UART_MASTER";
  return "NONE";
}

const char* runtimeModeName() {
  if (runtime_mode == RuntimeMode::VOLTAGE_FOC) return "VOLTAGE_FOC";
  if (runtime_mode == RuntimeMode::CURRENT_FOC) return "CURRENT_FOC";
  return "PASSIVE";
}

bool hardwareEnableConfigured() { return config.hardware_enable_pin >= 0; }
bool hardwareEnableActive() {
  if (!hardwareEnableConfigured()) return true;
  return digitalRead(config.hardware_enable_pin) == config.hardware_enable_active_level;
}
void configureHardwareEnableInput() {
  if (!hardwareEnableConfigured()) return;
  pinMode(config.hardware_enable_pin,
          config.hardware_enable_active_level ? INPUT_PULLDOWN : INPUT_PULLUP);
}

const char* stateName() {
  if (estop_latched) return "ESTOP";
  if (strcmp(fault_code, "NONE") != 0) return "FAULT";
  if (armed) return "ARMED";
  if (foc_ready) return "READY_DISABLED";
  if (current_sense_ready) return "CURRENT_ZERO_READY";
  if (calibration_valid) return "CAL_SAVED";
  return "PASSIVE_READY";
}

float clampSymmetric(float value, float limit) {
  return clampFloat(value, -fabsf(limit), fabsf(limit));
}

float relativeAngleRad() {
  const float raw = (foc_ready && armed) ? motor.shaft_angle : sensor.getAngle();
  return static_cast<float>(config.user_direction_sign) * (raw - zero_offset_raw_rad);
}

float relativeVelocityRadS() {
  const float raw = (foc_ready && armed) ? motor.shaft_velocity : sensor.getVelocity();
  return static_cast<float>(config.user_direction_sign) * raw;
}

float slewLimit(float desired, float previous, float rate, float dt_s) {
  if (rate <= 0.0f) return desired;
  const float step = rate * dt_s;
  return previous + clampFloat(desired - previous, -step, step);
}

bool readRawAngle() {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  encoder_bus.write(0x0C);
  if (encoder_bus.endTransmission(false) != 0) return false;
  const size_t received = encoder_bus.requestFrom(static_cast<int>(AS5600_ADDRESS), 2, true);
  if (received != 2) return false;
  const uint8_t msb = static_cast<uint8_t>(encoder_bus.read());
  const uint8_t lsb = static_cast<uint8_t>(encoder_bus.read());
  raw_angle = static_cast<uint16_t>(((msb & 0x0F) << 8) | lsb);
  return true;
}

bool probeAs5600() {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  const bool ack = encoder_bus.endTransmission(true) == 0;
  const bool angle_ok = ack && readRawAngle();
  encoder_health = angle_ok ? "ENCODER_OK" : "I2C_ERROR";
  return angle_ok;
}

void setOutputsSafe() {
  target_iq_user_a = 0.0f;
  applied_iq_user_a = 0.0f;
  target_voltage_user_v = 0.0f;
  if (foc_ready) {
    motor.move(0.0f);
    motor.disable();
  } else if (driver_ready) {
    driver.disable();
  } else {
    digitalWrite(M0_ENABLE, LOW);
  }
  armed = false;
}

void sendStructuredEvent(const char* level, const char* name, const char* detail = nullptr) {
  sendEvent(*reply_port, level, name, detail);
}

void latchFault(const char* code, const char* detail = nullptr) {
  fault_code = code;
  setOutputsSafe();
  sendStructuredEvent("ERROR", code, detail);
}

void applyConfigToRuntime() {
  config.supply_voltage_v = clampFloat(config.supply_voltage_v, 12.0f, 24.0f);
  config.driver_voltage_limit_v = clampFloat(config.driver_voltage_limit_v, 0.2f, config.supply_voltage_v);
  config.alignment_voltage_v = clampFloat(config.alignment_voltage_v, 0.2f, config.driver_voltage_limit_v);
  config.board_current_ceiling_a = 6.0f;
  config.motor_current_rating_a = clampFloat(config.motor_current_rating_a, 0.05f, config.board_current_ceiling_a);
  config.max_current_a = clampFloat(config.max_current_a, 0.02f,
      fminf(config.motor_current_rating_a, config.board_current_ceiling_a));
  config.max_velocity_rad_s = clampFloat(config.max_velocity_rad_s, 0.1f, 1000.0f);
  config.current_slew_a_s = clampFloat(config.current_slew_a_s, 0.0f, 100.0f);
  if (config.min_position_rad >= config.max_position_rad) {
    config.min_position_rad = -3.14159f;
    config.max_position_rad = 3.14159f;
  }
  config.user_direction_sign = config.user_direction_sign < 0 ? -1 : 1;
  config.sensor_direction = config.sensor_direction < 0 ? -1 : 1;

  driver.voltage_power_supply = config.supply_voltage_v;
  driver.voltage_limit = config.driver_voltage_limit_v;
  motor.voltage_sensor_align = config.alignment_voltage_v;
  motor.voltage_limit = config.driver_voltage_limit_v;
  motor.current_limit = config.max_current_a;
  motor.PID_current_q.P = config.current_p;
  motor.PID_current_q.I = config.current_i;
  motor.PID_current_d.P = config.current_p;
  motor.PID_current_d.I = config.current_i;
  motor.LPF_current_q.Tf = 0.002f;
  motor.LPF_current_d.Tf = 0.002f;
}

bool ensureDriverReady() {
  if (driver_ready) return true;
  applyConfigToRuntime();
  if (!driver.init()) {
    fault_code = "DRIVER_INIT";
    driver.disable();
    return false;
  }
  driver.disable();
  driver_ready = true;
  return true;
}

bool ensureCurrentSenseReady() {
  if (current_sense_ready) return true;
  if (!ensureDriverReady()) return false;
  current_sense.linkDriver(&driver);
  current_sense.skip_align = false;
  if (!current_sense.init()) {
    fault_code = "CURRENT_SENSE_INIT";
    driver.disable();
    return false;
  }
  current_sense_ready = true;
  driver.disable();
  return true;
}

void captureCalibrationFromRuntime() {
  config.valid = true;
  config.schema = 3;
  config.zero_electric_angle = motor.zero_electric_angle;
  config.sensor_direction = motor.sensor_direction == Direction::CCW ? -1 : 1;
  config.current_pin_a = current_sense.pinA;
  config.current_pin_b = current_sense.pinB;
  config.current_pin_c = current_sense.pinC;
  config.current_gain_a = current_sense.gain_a;
  config.current_gain_b = current_sense.gain_b;
  config.current_gain_c = current_sense.gain_c;
}

bool initializeVoltageFoc() {
  if (runtime_mode != RuntimeMode::NONE || foc_ready || init_attempted) return false;
  if (estop_latched || strcmp(fault_code, "NONE") != 0) return false;
  init_attempted = true;
  sendStructuredEvent("INFO", "VOLTAGE_FOC_INIT_BEGIN", "MOTOR_WILL_ALIGN");
  if (!ensureDriverReady()) return false;
  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  if (!motor.init()) { fault_code = "MOTOR_INIT"; driver.disable(); return false; }
  if (!motor.initFOC()) { fault_code = "FOC_ALIGNMENT"; driver.disable(); return false; }
  runtime_mode = RuntimeMode::VOLTAGE_FOC;
  foc_ready = true;
  zero_offset_raw_rad = motor.shaft_angle;
  setOutputsSafe();
  fault_code = "NONE";
  sendStructuredEvent("INFO", "VOLTAGE_FOC_READY", "REBOOT_BEFORE_CURRENT_CALIBRATION");
  return true;
}

bool initializeCurrentFoc(bool use_saved_calibration) {
  if (runtime_mode != RuntimeMode::NONE || foc_ready || init_attempted) return false;
  if (estop_latched || strcmp(fault_code, "NONE") != 0) return false;
  if (use_saved_calibration && !calibration_valid) return false;

  init_attempted = true;
  sendStructuredEvent("INFO", "CURRENT_FOC_INIT_BEGIN",
      use_saved_calibration ? "SAVED_CAL_NO_ALIGNMENT" : "FULL_ALIGNMENT_MOTOR_WILL_MOVE");
  if (!ensureDriverReady()) return false;

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  if (!motor.init()) { fault_code = "MOTOR_INIT"; driver.disable(); return false; }

  current_sense.linkDriver(&driver);
  if (use_saved_calibration) {
    current_sense.pinA = config.current_pin_a;
    current_sense.pinB = config.current_pin_b;
    current_sense.pinC = config.current_pin_c;
    current_sense.gain_a = config.current_gain_a;
    current_sense.gain_b = config.current_gain_b;
    current_sense.gain_c = config.current_gain_c;
    current_sense.skip_align = true;
  } else {
    current_sense.skip_align = false;
  }
  if (!current_sense_ready) {
    if (!current_sense.init()) { fault_code = "CURRENT_SENSE_INIT"; driver.disable(); return false; }
    current_sense_ready = true;
  }
  motor.linkCurrentSense(&current_sense);

  if (use_saved_calibration) {
    motor.sensor_direction = config.sensor_direction < 0 ? Direction::CCW : Direction::CW;
    motor.zero_electric_angle = config.zero_electric_angle;
  }
  if (!motor.initFOC()) {
    fault_code = use_saved_calibration ? "SAVED_CAL_INVALID" : "FOC_ALIGNMENT";
    driver.disable();
    return false;
  }

  if (!use_saved_calibration) {
    captureCalibrationFromRuntime();
    if (!calibration_store.save(config)) { fault_code = "CAL_SAVE_FAILED"; driver.disable(); return false; }
    calibration_valid = true;
    sendStructuredEvent("INFO", "CALIBRATION_SAVED", "NVS");
  }

  runtime_mode = RuntimeMode::CURRENT_FOC;
  foc_ready = true;
  zero_offset_raw_rad = motor.shaft_angle;
  setOutputsSafe();
  fault_code = "NONE";
  sendStructuredEvent("INFO", "CURRENT_FOC_READY", "MOTOR_DISABLED;TARGET_ZERO");
  return true;
}

void sendHello(Print& out) {
  out.print("MKS_HELLO,MKS_ESP32FOC_V1_UNIFIED_NODE,5.0.0,");
  out.print(NODE_BAUD);
  out.println(",USB_DIRECT;UART_MASTER;EXCLUSIVE_OWNER;ENCODER;CURRENT_ZERO;VOLTAGE_FOC;CURRENT_FOC;NVS_CAL;IQ_SETPOINT;WATCHDOG;LOCAL_LIMITS;ESTOP;24V_CONFIG;UART_PIN_CONFIG");
}

void sendState(Print& out) {
  out.print("MKS_STATE,");
  out.print(stateName()); out.print(',');
  out.print(foc_ready ? 1 : 0); out.print(',');
  out.print(calibration_valid ? 1 : 0); out.print(',');
  out.print(armed ? 1 : 0); out.print(',');
  out.print(fault_code); out.print(',');
  out.print("mode="); out.print(runtimeModeName());
  out.print(";owner="); out.print(ownerName());
  out.print(";imax="); out.print(config.max_current_a, 4);
  out.print(";vmax="); out.print(config.max_velocity_rad_s, 4);
  out.print(";supply="); out.print(config.supply_voltage_v, 3);
  out.print(";motor_imax="); out.print(config.motor_current_rating_a, 3);
  out.print(";uart_rx="); out.print(config.uart_rx_pin);
  out.print(";uart_tx="); out.print(config.uart_tx_pin);
  out.print(";cal_schema="); out.println(config.schema);
}

void sendConfig(Print& out) {
  // Keep the original first 11 fields stable for the Arduino/master GUI.
  out.print("MKS_CONFIG,");
  out.print(config.supply_voltage_v, 4); out.print(',');
  out.print(config.driver_voltage_limit_v, 4); out.print(',');
  out.print(config.alignment_voltage_v, 4); out.print(',');
  out.print(config.max_current_a, 4); out.print(',');
  out.print(config.motor_current_rating_a, 4); out.print(',');
  out.print(config.max_velocity_rad_s, 4); out.print(',');
  out.print(config.uart_rx_pin); out.print(',');
  out.print(config.uart_tx_pin); out.print(',');
  out.print(config.hardware_enable_pin); out.print(',');
  out.print(config.hardware_enable_active_level); out.print(',');
  out.print(NODE_BAUD); out.print(',');
  // Extended direct-bench fields follow after the compatibility prefix.
  out.print(config.min_position_rad, 6); out.print(',');
  out.print(config.max_position_rad, 6); out.print(',');
  out.print(config.current_slew_a_s, 4); out.print(',');
  out.print(config.current_p, 4); out.print(',');
  out.print(config.current_i, 4); out.print(',');
  out.print(config.torque_constant_nm_a, 6); out.print(',');
  out.println(config.user_direction_sign);
}

void publishTelemetry(Print& out) {
  PhaseCurrent_s phase = {NAN, NAN, NAN};
  if (current_sense_ready) phase = current_sense.getPhaseCurrents();
  const float iq_user = (runtime_mode == RuntimeMode::CURRENT_FOC && foc_ready)
      ? static_cast<float>(config.user_direction_sign) * motor.current.q : NAN;
  const float id = (runtime_mode == RuntimeMode::CURRENT_FOC && foc_ready) ? motor.current.d : NAN;

  out.print("MKS_TEL,");
  out.print(sample_index++); out.print(',');
  out.print(millis()); out.print(',');
  out.print(stateName()); out.print(',');
  out.print(foc_ready ? 1 : 0); out.print(',');
  out.print(calibration_valid ? 1 : 0); out.print(',');
  out.print(armed ? 1 : 0); out.print(',');
  printFloat(out, relativeAngleRad()); out.print(',');
  printFloat(out, relativeVelocityRadS()); out.print(',');
  printFloat(out, runtime_mode == RuntimeMode::CURRENT_FOC ? applied_iq_user_a : target_voltage_user_v); out.print(',');
  printFloat(out, iq_user); out.print(',');
  printFloat(out, id); out.print(',');
  printFloat(out, phase.a); out.print(',');
  printFloat(out, phase.b); out.print(',');
  printFloat(out, phase.c); out.print(',');
  out.print(encoder_health); out.print(',');
  out.print(fault_code); out.print(',');
  out.print(foc_ready ? loopfoc_time_us : 0); out.print(',');
  out.print(last_command_seq); out.print(',');
  out.print(raw_angle); out.print(',');
  out.print(analogRead(CURRENT_A_PIN)); out.print(',');
  out.print(analogRead(CURRENT_B_PIN)); out.print(',');
  out.print(runtimeModeName()); out.print(',');
  out.print(ownerName()); out.print(',');
  out.print(config.supply_voltage_v, 3); out.print(',');
  out.print(target_voltage_user_v, 6); out.print(',');
  out.print(current_sense_ready ? 1 : 0);
  out.println();
}

bool sourceMayClaim(CommandOwner source) {
  return owner == CommandOwner::NONE || owner == source;
}

bool claimOwner(CommandOwner source, Print& out, long id) {
  if (!sourceMayClaim(source)) {
    sendNack(out, id, owner == CommandOwner::USB_DIRECT ? "OWNER_USB_DIRECT" : "OWNER_UART_MASTER");
    return false;
  }
  owner = source;
  last_owner_contact_ms = millis();
  reply_port = &out;
  return true;
}

bool requireDisarmed(Print& out, const ParsedCommand& cmd) {
  if (armed) { sendNack(out, cmd.id, "DISARM_FIRST"); return false; }
  return true;
}

void processCommand(ParsedCommand& cmd, CommandOwner source, Print& out) {
  reply_port = &out;

  if (strcmp(cmd.verb, "CLAIM") == 0) {
    if (claimOwner(source, out, cmd.id)) sendAck(out, cmd.id, cmd.verb, ownerName());
    return;
  }
  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello(out);
    if (cmd.id > 0) sendAck(out, cmd.id, cmd.verb);
    return;
  }
  if (strcmp(cmd.verb, "GET_STATE") == 0) {
    sendState(out);
    if (cmd.id > 0) sendAck(out, cmd.id, cmd.verb);
    return;
  }

  // UART master claims automatically. USB direct must claim explicitly.
  if (source == CommandOwner::UART_MASTER && owner == CommandOwner::NONE) owner = source;
  if (owner != source) {
    sendNack(out, cmd.id, owner == CommandOwner::USB_DIRECT ? "OWNER_USB_DIRECT" : "CLAIM_DIRECT_FIRST");
    return;
  }
  last_owner_contact_ms = millis();

  if (strcmp(cmd.verb, "RELEASE") == 0) {
    if (armed) { sendNack(out, cmd.id, "DISARM_FIRST"); return; }
    telemetry_enabled = false;
    owner = CommandOwner::NONE;
    sendAck(out, cmd.id, cmd.verb, "OWNER_RELEASED");
  } else if (strcmp(cmd.verb, "PING") == 0 || strcmp(cmd.verb, "HEARTBEAT") == 0) {
    if (cmd.id > 0) sendAck(out, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    sendAck(out, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    sendAck(out, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "CURRENT_ZERO") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    if (current_sense_ready) { sendAck(out, cmd.id, cmd.verb, "ALREADY_READY_DISABLED"); return; }
    if (runtime_mode != RuntimeMode::NONE) { sendNack(out, cmd.id, "CURRENT_SENSE_NOT_AVAILABLE_IN_THIS_RUNTIME"); return; }
    if (ensureCurrentSenseReady()) sendAck(out, cmd.id, cmd.verb, "READY_DISABLED");
    else sendNack(out, cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "INIT_VOLTAGE_FOC") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    if (calibration_valid) { sendNack(out, cmd.id, "ERASE_CAL_AND_REBOOT_FOR_VOLTAGE_STAGE"); return; }
    if (initializeVoltageFoc()) sendAck(out, cmd.id, cmd.verb, "READY_DISABLED");
    else sendNack(out, cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "CALIBRATE") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    if (calibration_valid || runtime_mode != RuntimeMode::NONE || init_attempted) {
      sendNack(out, cmd.id, "ERASE_OR_REBOOT_BEFORE_CALIBRATION"); return;
    }
    if (initializeCurrentFoc(false)) sendAck(out, cmd.id, cmd.verb, "CAL_SAVED_READY_DISABLED");
    else sendNack(out, cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "INIT_SAVED") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    if (foc_ready && runtime_mode == RuntimeMode::CURRENT_FOC) sendAck(out, cmd.id, cmd.verb, "ALREADY_READY");
    else if (initializeCurrentFoc(true)) sendAck(out, cmd.id, cmd.verb, "READY_DISABLED");
    else sendNack(out, cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "ERASE_CAL") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    setOutputsSafe();
    if (calibration_store.eraseCalibrationKeepSettings(config)) {
      calibration_valid = false; config.valid = false;
      sendAck(out, cmd.id, cmd.verb, "REBOOT_REQUIRED");
    } else sendNack(out, cmd.id, "ERASE_FAILED");
  } else if (strcmp(cmd.verb, "REBOOT") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    sendAck(out, cmd.id, cmd.verb, "REBOOTING");
    delay(100); ESP.restart();
  } else if (strcmp(cmd.verb, "SAVE_CONFIG") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    if (foc_ready && runtime_mode == RuntimeMode::CURRENT_FOC) captureCalibrationFromRuntime();
    const bool ok = calibration_valid ? calibration_store.save(config) : calibration_store.saveSettings(config);
    if (ok) sendAck(out, cmd.id, cmd.verb, "SAVED_TO_NVS"); else sendNack(out, cmd.id, "SAVE_FAILED");
  } else if (strcmp(cmd.verb, "ARM") == 0) {
    if (estop_latched) sendNack(out, cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (strcmp(fault_code, "NONE") != 0) sendNack(out, cmd.id, fault_code);
    else if (!hardwareEnableActive()) sendNack(out, cmd.id, "HARDWARE_ENABLE_INACTIVE");
    else if (!foc_ready) sendNack(out, cmd.id, "FOC_NOT_READY");
    else {
      target_iq_user_a = 0.0f; applied_iq_user_a = 0.0f; target_voltage_user_v = 0.0f;
      motor.enable(); motor.move(0.0f); armed = true; last_owner_contact_ms = millis();
      sendAck(out, cmd.id, cmd.verb, "TARGET_ZERO");
    }
  } else if (strcmp(cmd.verb, "DISARM") == 0 || strcmp(cmd.verb, "DISABLE") == 0) {
    setOutputsSafe(); sendAck(out, cmd.id, cmd.verb, "DISABLED");
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    setOutputsSafe(); estop_latched = true; fault_code = "ESTOP_LATCHED";
    sendAck(out, cmd.id, cmd.verb, "REBOOT_REQUIRED");
  } else if (strcmp(cmd.verb, "CLEAR_FAULT") == 0) {
    if (estop_latched) sendNack(out, cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (!requireDisarmed(out, cmd)) return;
    else { fault_code = "NONE"; consecutive_encoder_i2c_failures = 0; overcurrent_start_ms = 0; sendAck(out, cmd.id, cmd.verb, "CLEARED"); }
  } else if (strcmp(cmd.verb, "SET_ZERO") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    sensor.update(); zero_offset_raw_rad = sensor.getAngle(); sendAck(out, cmd.id, cmd.verb, "ANGLE_ZEROED");
  } else if (strcmp(cmd.verb, "SET_IQ") == 0) {
    int seq = 0; float value = 0.0f;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], seq) || !parseFloat(cmd.args[1], value)) { sendNack(out, cmd.id, "INVALID_SETPOINT"); return; }
    if (!armed || runtime_mode != RuntimeMode::CURRENT_FOC) { sendNack(out, cmd.id, "CURRENT_FOC_ARM_REQUIRED"); return; }
    last_command_seq = static_cast<uint32_t>(seq);
    target_iq_user_a = clampSymmetric(value, config.max_current_a);
    if (cmd.id > 0) sendAck(out, cmd.id, cmd.verb, "SET");
  } else if (strcmp(cmd.verb, "SET_VOLTAGE") == 0) {
    int seq = 0; float value = 0.0f;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], seq) || !parseFloat(cmd.args[1], value)) { sendNack(out, cmd.id, "INVALID_SETPOINT"); return; }
    if (!armed || runtime_mode != RuntimeMode::VOLTAGE_FOC) { sendNack(out, cmd.id, "VOLTAGE_FOC_ARM_REQUIRED"); return; }
    last_command_seq = static_cast<uint32_t>(seq);
    target_voltage_user_v = clampSymmetric(value, config.driver_voltage_limit_v);
    if (cmd.id > 0) sendAck(out, cmd.id, cmd.verb, "SET");
  } else if (strcmp(cmd.verb, "GET_CONFIG") == 0) {
    sendConfig(out); sendAck(out, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "SET_UART_PINS") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    int rx_pin = -1, tx_pin = -1;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], rx_pin) || !parseInt(cmd.args[1], tx_pin)) { sendNack(out, cmd.id, "INVALID_UART_PINS"); return; }
    if (rx_pin == tx_pin || !uartPinAllowed(rx_pin) || !uartPinAllowed(tx_pin)) { sendNack(out, cmd.id, "UART_PIN_CONFLICT_OR_RESERVED"); return; }
    config.uart_rx_pin = rx_pin; config.uart_tx_pin = tx_pin;
    if (calibration_store.saveSettings(config)) sendAck(out, cmd.id, cmd.verb, "SAVED_REBOOT_AND_REWIRE_REQUIRED");
    else sendNack(out, cmd.id, "UART_SAVE_FAILED");
  } else if (strcmp(cmd.verb, "SET_HW_ENABLE") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    int pin = -1, active_level = 1;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], pin) || !parseInt(cmd.args[1], active_level)) { sendNack(out, cmd.id, "INVALID_HW_ENABLE"); return; }
    if (pin >= 0 && !uartPinAllowed(pin)) { sendNack(out, cmd.id, "HW_ENABLE_PIN_CONFLICT_OR_RESERVED"); return; }
    config.hardware_enable_pin = pin; config.hardware_enable_active_level = active_level ? 1 : 0;
    if (calibration_store.saveSettings(config)) sendAck(out, cmd.id, cmd.verb, "SAVED_REBOOT_REQUIRED");
    else sendNack(out, cmd.id, "HW_ENABLE_SAVE_FAILED");
  } else if (strcmp(cmd.verb, "SET_POWER") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    float supply = 0.0f, vlimit = 0.0f, valign = 0.0f;
    if (cmd.arg_count < 3 || !parseFloat(cmd.args[0], supply) || !parseFloat(cmd.args[1], vlimit) || !parseFloat(cmd.args[2], valign)) { sendNack(out, cmd.id, "INVALID_POWER"); return; }
    config.supply_voltage_v = supply; config.driver_voltage_limit_v = vlimit; config.alignment_voltage_v = valign;
    applyConfigToRuntime(); sendAck(out, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_LIMITS") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    float values[6] = {0};
    if (cmd.arg_count < 6) { sendNack(out, cmd.id, "LIMITS_REQUIRE_6_ARGS"); return; }
    for (int i = 0; i < 6; ++i) if (!parseFloat(cmd.args[i], values[i])) { sendNack(out, cmd.id, "INVALID_LIMITS"); return; }
    if (values[2] >= values[3]) { sendNack(out, cmd.id, "POSITION_RANGE_INVALID"); return; }
    config.max_current_a = values[0]; config.max_velocity_rad_s = values[1];
    config.min_position_rad = values[2]; config.max_position_rad = values[3];
    config.current_slew_a_s = values[4]; config.motor_current_rating_a = values[5];
    applyConfigToRuntime(); sendAck(out, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_CURRENT_PI") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    float p = 0.0f, i = 0.0f;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], p) || !parseFloat(cmd.args[1], i)) { sendNack(out, cmd.id, "INVALID_CURRENT_PI"); return; }
    config.current_p = clampFloat(p, 0.0f, 20.0f); config.current_i = clampFloat(i, 0.0f, 2000.0f);
    applyConfigToRuntime(); sendAck(out, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_MOTOR") == 0) {
    if (!requireDisarmed(out, cmd)) return;
    float kt = 0.0f; int sign = 1;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], kt) || !parseInt(cmd.args[1], sign)) { sendNack(out, cmd.id, "INVALID_MOTOR_CONFIG"); return; }
    config.torque_constant_nm_a = clampFloat(kt, 0.0f, 10.0f); config.user_direction_sign = sign < 0 ? -1 : 1;
    sendAck(out, cmd.id, cmd.verb, "UPDATED_RAM");
  } else {
    sendNack(out, cmd.id, "UNKNOWN_COMMAND");
  }
}

void updateTargetSlew() {
  const uint32_t now_us = micros();
  if (now_us - last_control_us < CONTROL_PERIOD_US) return;
  const float dt_s = last_control_us == 0 ? 0.001f : (now_us - last_control_us) * 1.0e-6f;
  last_control_us = now_us;
  const float desired = armed ? target_iq_user_a : 0.0f;
  applied_iq_user_a = slewLimit(desired, applied_iq_user_a, config.current_slew_a_s, dt_s);
  applied_iq_user_a = clampSymmetric(applied_iq_user_a, config.max_current_a);
}

void runLocalSafety() {
  if (!armed || !foc_ready) return;
  const uint32_t now = millis();
  if (!hardwareEnableActive()) { latchFault("HW_ENABLE_LOST"); return; }
  if (now - last_owner_contact_ms > OWNER_WATCHDOG_MS) { latchFault("COMMAND_TIMEOUT"); return; }
  const float velocity = relativeVelocityRadS();
  const float angle = relativeAngleRad();
  if (fabsf(velocity) > config.max_velocity_rad_s) { latchFault("OVERSPEED"); return; }
  if (angle < config.min_position_rad || angle > config.max_position_rad) { latchFault("POSITION_LIMIT"); return; }
  if (runtime_mode == RuntimeMode::CURRENT_FOC) {
    const float iq_user = static_cast<float>(config.user_direction_sign) * motor.current.q;
    if (fabsf(iq_user) > config.max_current_a * 1.25f) {
      if (overcurrent_start_ms == 0) overcurrent_start_ms = now;
      if (now - overcurrent_start_ms >= OVERCURRENT_DEBOUNCE_MS) { latchFault("OVERCURRENT"); return; }
    } else overcurrent_start_ms = 0;
  }
  if (consecutive_encoder_i2c_failures >= 3) latchFault("ENCODER_I2C", encoder_health);
}

void pollPort(Stream& stream, LineReader& reader, CommandOwner source) {
  char* line = nullptr;
  while (reader.poll(stream, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) processCommand(cmd, source, stream);
    else sendEvent(stream, "WARN", "BAD_COMMAND");
  }
  if (reader.takeOverflowFlag()) sendEvent(stream, "WARN", "RX_OVERFLOW");
}

}  // namespace

void setup() {
  pinMode(M0_ENABLE, OUTPUT);
  pinMode(M1_ENABLE, OUTPUT);
  digitalWrite(M0_ENABLE, LOW);
  digitalWrite(M1_ENABLE, LOW);
  analogReadResolution(12);

  Serial.begin(USB_BAUD);
  calibration_valid = calibration_store.load(config);
  config.valid = calibration_valid;
  applyConfigToRuntime();
  configureHardwareEnableInput();
  uart_serial.begin(NODE_BAUD, SERIAL_8N1, config.uart_rx_pin, config.uart_tx_pin);
  delay(250);

  encoder_bus.begin(M0_SDA, M0_SCL, 400000UL);
  sensor.init(&encoder_bus);
  sensor.update();
  zero_offset_raw_rad = sensor.getAngle();
  probeAs5600();
  last_owner_contact_ms = millis();

  sendHello(Serial);
  sendHello(uart_serial);
  if (calibration_valid) {
    reply_port = &Serial;
    initializeCurrentFoc(true);
  }
}

void loop() {
  pollPort(Serial, usb_reader, CommandOwner::USB_DIRECT);
  pollPort(uart_serial, uart_reader, CommandOwner::UART_MASTER);

  const uint32_t now_ms = millis();
  if (foc_ready && armed) {
    const uint32_t foc_start_us = micros();
    motor.loopFOC();
    loopfoc_time_us = micros() - foc_start_us;
    if (runtime_mode == RuntimeMode::CURRENT_FOC) {
      updateTargetSlew();
      const float physical_iq = static_cast<float>(config.user_direction_sign) * applied_iq_user_a;
      motor.move(physical_iq);
    } else {
      motor.move(static_cast<float>(config.user_direction_sign) * target_voltage_user_v);
    }
  } else {
    sensor.update();
  }

  if (now_ms - last_encoder_probe_ms >= ENCODER_PROBE_PERIOD_MS) {
    last_encoder_probe_ms = now_ms;
    if (!probeAs5600()) { if (consecutive_encoder_i2c_failures < 255) ++consecutive_encoder_i2c_failures; }
    else consecutive_encoder_i2c_failures = 0;
  }

  runLocalSafety();

  if (!armed && owner != CommandOwner::NONE && now_ms - last_owner_contact_ms > OWNER_RELEASE_IDLE_MS) {
    owner = CommandOwner::NONE;
    telemetry_enabled = false;
  }

  if (telemetry_enabled && owner != CommandOwner::NONE && now_ms - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now_ms;
    if (owner == CommandOwner::USB_DIRECT) publishTelemetry(Serial);
    else publishTelemetry(uart_serial);
  }
}
