#include <Arduino.h>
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

// We reuse the unused M1 encoder connector as the 3.3 V UART link.
// M1 SDA_1/GPIO23 = node RX, M1 SCL_1/GPIO5 = node TX.
constexpr uint32_t NODE_BAUD = 230400;  // fixed link baud; pins are loaded from NVS
constexpr uint32_t USB_DEBUG_BAUD = 115200;
constexpr uint32_t NODE_WATCHDOG_MS = 250;
constexpr uint32_t TELEMETRY_PERIOD_MS = 10;      // 100 Hz to Arduino master
constexpr uint32_t ENCODER_PROBE_PERIOD_MS = 250;
constexpr uint32_t OVERCURRENT_DEBOUNCE_MS = 100;
constexpr uint32_t CONTROL_PERIOD_US = 1000;      // target slew update at 1 kHz

TwoWire encoder_bus(0);
HardwareSerial node_serial(2);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, M0_ENABLE);
BLDCMotor motor(MOTOR_POLE_PAIRS);
InlineCurrentSense current_sense(SHUNT_OHM, AMPLIFIER_GAIN, CURRENT_A_PIN, CURRENT_B_PIN);
LineReader line_reader;
CalibrationStore calibration_store;
NodeCalibration config;

bool calibration_valid = false;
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
float zero_offset_raw_rad = 0.0f;
uint32_t last_master_contact_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t last_encoder_probe_ms = 0;
uint32_t last_control_us = 0;
uint32_t overcurrent_start_ms = 0;
uint32_t sample_index = 0;
uint32_t last_command_seq = 0;
uint32_t loopfoc_time_us = 0;

bool hardwareEnableConfigured() {
  return config.hardware_enable_pin >= 0;
}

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
  if (!calibration_valid) return "NEEDS_CAL";
  if (!foc_ready) return init_attempted ? "INIT_FAILED" : "CAL_SAVED";
  if (armed) return "ARMED";
  return "READY_DISABLED";
}

float clampSymmetric(float value, float limit) {
  return clampFloat(value, -fabsf(limit), fabsf(limit));
}

float relativeAngleRad() {
  // While disarmed, loopFOC is intentionally stopped. Use the live sensor
  // value so angle telemetry and SET_ZERO remain valid without energising PWM.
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

bool probeAs5600() {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  const bool ok = encoder_bus.endTransmission(true) == 0;
  encoder_health = ok ? "ENCODER_OK" : "I2C_ERROR";
  return ok;
}

void setOutputsSafe() {
  target_iq_user_a = 0.0f;
  applied_iq_user_a = 0.0f;
  if (foc_ready) {
    motor.move(0.0f);
    motor.disable();
  } else {
    driver.disable();
  }
  armed = false;
}

void sendEventBoth(const char* level, const char* name, const char* detail = nullptr) {
  sendEvent(node_serial, level, name, detail);
  Serial.print("["); Serial.print(level); Serial.print("] "); Serial.print(name);
  if (detail != nullptr && *detail != '\0') { Serial.print(" : "); Serial.print(detail); }
  Serial.println();
}

void latchFault(const char* code, const char* detail = nullptr) {
  fault_code = code;
  setOutputsSafe();
  sendEventBoth("ERROR", code, detail);
}

void applyConfigToRuntime() {
  config.supply_voltage_v = clampFloat(config.supply_voltage_v, 12.0f, 24.0f);
  config.driver_voltage_limit_v = clampFloat(
      config.driver_voltage_limit_v, 0.2f, config.supply_voltage_v);
  config.alignment_voltage_v = clampFloat(
      config.alignment_voltage_v, 0.2f, config.driver_voltage_limit_v);
  config.board_current_ceiling_a = 6.0f;
  config.motor_current_rating_a = clampFloat(
      config.motor_current_rating_a, 0.05f, config.board_current_ceiling_a);
  config.max_current_a = clampFloat(
      config.max_current_a, 0.02f, fminf(config.motor_current_rating_a, config.board_current_ceiling_a));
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

void captureCalibrationFromRuntime() {
  config.valid = true;
  config.schema = 2;
  config.zero_electric_angle = motor.zero_electric_angle;
  config.sensor_direction = motor.sensor_direction == Direction::CCW ? -1 : 1;
  config.current_pin_a = current_sense.pinA;
  config.current_pin_b = current_sense.pinB;
  config.current_pin_c = current_sense.pinC;
  config.current_gain_a = current_sense.gain_a;
  config.current_gain_b = current_sense.gain_b;
  config.current_gain_c = current_sense.gain_c;
}

bool initializeFoc(bool use_saved_calibration) {
  if (foc_ready) return true;
  if (init_attempted || estop_latched || strcmp(fault_code, "NONE") != 0) return false;
  if (use_saved_calibration && !calibration_valid) return false;

  init_attempted = true;
  sendEventBoth("INFO", "FOC_INIT_BEGIN", use_saved_calibration ? "SAVED_CAL_NO_MOTION" : "FULL_ALIGNMENT_MOTOR_WILL_MOVE");
  applyConfigToRuntime();

  if (!driver.init()) {
    fault_code = "DRIVER_INIT";
    driver.disable();
    sendEventBoth("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::foc_current;
  if (!motor.init()) {
    fault_code = "MOTOR_INIT";
    driver.disable();
    sendEventBoth("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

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

  if (!current_sense.init()) {
    fault_code = "CURRENT_SENSE_INIT";
    driver.disable();
    sendEventBoth("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }
  motor.linkCurrentSense(&current_sense);

  if (use_saved_calibration) {
    motor.sensor_direction = config.sensor_direction < 0 ? Direction::CCW : Direction::CW;
    motor.zero_electric_angle = config.zero_electric_angle;
  }

  if (!motor.initFOC()) {
    fault_code = use_saved_calibration ? "SAVED_CAL_INVALID" : "FOC_ALIGNMENT";
    driver.disable();
    sendEventBoth("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

  if (!use_saved_calibration) {
    captureCalibrationFromRuntime();
    if (!calibration_store.save(config)) {
      fault_code = "CAL_SAVE_FAILED";
      driver.disable();
      sendEventBoth("ERROR", "FOC_INIT_FAILED", fault_code);
      return false;
    }
    calibration_valid = true;
    sendEventBoth("INFO", "CALIBRATION_SAVED", "NVS");
  }

  foc_ready = true;
  zero_offset_raw_rad = motor.shaft_angle;
  target_iq_user_a = 0.0f;
  applied_iq_user_a = 0.0f;
  motor.move(0.0f);
  motor.disable();
  armed = false;
  fault_code = "NONE";
  sendEventBoth("INFO", "FOC_READY", "MOTOR_DISABLED;TARGET_ZERO");
  return true;
}

void sendHello() {
  node_serial.print("MKS_HELLO,MKS_ESP32FOC_V1_NODE,4.0.0,");
  node_serial.print(NODE_BAUD);
  node_serial.println(",CURRENT_FOC;NVS_CAL;IQ_SETPOINT;WATCHDOG;LOCAL_LIMITS;ESTOP;24V_CONFIG;UART_PIN_CONFIG;ENCODER_I2C_ONLY");
}

void sendState() {
  node_serial.print("MKS_STATE,");
  node_serial.print(stateName()); node_serial.print(',');
  node_serial.print(foc_ready ? 1 : 0); node_serial.print(',');
  node_serial.print(calibration_valid ? 1 : 0); node_serial.print(',');
  node_serial.print(armed ? 1 : 0); node_serial.print(',');
  node_serial.print(fault_code); node_serial.print(',');
  node_serial.print("imax="); node_serial.print(config.max_current_a, 4);
  node_serial.print(";vmax="); node_serial.print(config.max_velocity_rad_s, 4);
  node_serial.print(";kt="); node_serial.print(config.torque_constant_nm_a, 6);
  node_serial.print(";supply="); node_serial.print(config.supply_voltage_v, 3);
  node_serial.print(";motor_imax="); node_serial.print(config.motor_current_rating_a, 3);
  node_serial.print(";uart_rx="); node_serial.print(config.uart_rx_pin);
  node_serial.print(";uart_tx="); node_serial.print(config.uart_tx_pin);
  node_serial.print(";hw_en_pin="); node_serial.print(config.hardware_enable_pin);
  node_serial.print(";hw_en_active="); node_serial.print(config.hardware_enable_active_level);
  node_serial.print(";udir="); node_serial.print(config.user_direction_sign);
  node_serial.print(";cal_schema="); node_serial.println(config.schema);
}

void publishTelemetry() {
  PhaseCurrent_s phase = {NAN, NAN, NAN};
  if (foc_ready) phase = current_sense.getPhaseCurrents();
  const float iq_user = foc_ready
      ? static_cast<float>(config.user_direction_sign) * motor.current.q
      : NAN;
  const float id = foc_ready ? motor.current.d : NAN;

  node_serial.print("MKS_TEL,");
  node_serial.print(sample_index++); node_serial.print(',');
  node_serial.print(millis()); node_serial.print(',');
  node_serial.print(stateName()); node_serial.print(',');
  node_serial.print(foc_ready ? 1 : 0); node_serial.print(',');
  node_serial.print(calibration_valid ? 1 : 0); node_serial.print(',');
  node_serial.print(armed ? 1 : 0); node_serial.print(',');
  printFloat(node_serial, relativeAngleRad()); node_serial.print(',');
  printFloat(node_serial, relativeVelocityRadS()); node_serial.print(',');
  printFloat(node_serial, applied_iq_user_a); node_serial.print(',');
  printFloat(node_serial, iq_user); node_serial.print(',');
  printFloat(node_serial, id); node_serial.print(',');
  printFloat(node_serial, phase.a); node_serial.print(',');
  printFloat(node_serial, phase.b); node_serial.print(',');
  printFloat(node_serial, phase.c); node_serial.print(',');
  node_serial.print(encoder_health); node_serial.print(',');
  node_serial.print(fault_code); node_serial.print(',');
  node_serial.print(foc_ready ? loopfoc_time_us : 0); node_serial.print(',');
  node_serial.print(last_command_seq);
  node_serial.println();
}

bool requireDisarmed(const ParsedCommand& cmd) {
  if (armed) {
    sendNack(node_serial, cmd.id, "DISARM_FIRST");
    return false;
  }
  return true;
}

void processCommand(ParsedCommand& cmd) {
  last_master_contact_ms = millis();

  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello();
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "GET_STATE") == 0) {
    sendState();
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0 || strcmp(cmd.verb, "HEARTBEAT") == 0) {
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "CALIBRATE") == 0) {
    if (!requireDisarmed(cmd)) return;
    if (calibration_valid || foc_ready || init_attempted) {
      sendNack(node_serial, cmd.id, "ERASE_AND_REBOOT_BEFORE_RECALIBRATION");
      return;
    }
    if (initializeFoc(false)) sendAck(node_serial, cmd.id, cmd.verb, "CAL_SAVED_READY_DISABLED");
    else sendNack(node_serial, cmd.id, fault_code);
  } else if (strcmp(cmd.verb, "ERASE_CAL") == 0) {
    if (!requireDisarmed(cmd)) return;
    setOutputsSafe();
    const bool ok = calibration_store.eraseCalibrationKeepSettings(config);
    if (ok) {
      calibration_valid = false;
      config.valid = false;
      sendAck(node_serial, cmd.id, cmd.verb, "REBOOT_REQUIRED");
    } else {
      sendNack(node_serial, cmd.id, "ERASE_FAILED");
    }
  } else if (strcmp(cmd.verb, "SAVE_CONFIG") == 0) {
    if (!requireDisarmed(cmd)) return;
    if (!calibration_valid || !foc_ready) {
      sendNack(node_serial, cmd.id, "CALIBRATION_NOT_READY");
      return;
    }
    captureCalibrationFromRuntime();
    if (calibration_store.save(config)) sendAck(node_serial, cmd.id, cmd.verb, "SAVED_TO_NVS");
    else sendNack(node_serial, cmd.id, "SAVE_FAILED");
  } else if (strcmp(cmd.verb, "ARM") == 0) {
    if (estop_latched) sendNack(node_serial, cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (strcmp(fault_code, "NONE") != 0) sendNack(node_serial, cmd.id, fault_code);
    else if (!hardwareEnableActive()) sendNack(node_serial, cmd.id, "HARDWARE_ENABLE_INACTIVE");
    else if (!calibration_valid) sendNack(node_serial, cmd.id, "CALIBRATE_FIRST");
    else if (!foc_ready) sendNack(node_serial, cmd.id, "NODE_NOT_READY");
    else {
      target_iq_user_a = 0.0f;
      applied_iq_user_a = 0.0f;
      motor.enable();
      motor.move(0.0f);
      armed = true;
      last_master_contact_ms = millis();
      sendAck(node_serial, cmd.id, cmd.verb, "TARGET_ZERO");
      sendEventBoth("INFO", "NODE_ARMED", "TARGET_ZERO");
    }
  } else if (strcmp(cmd.verb, "DISARM") == 0 || strcmp(cmd.verb, "DISABLE") == 0) {
    setOutputsSafe();
    sendAck(node_serial, cmd.id, cmd.verb, "DISABLED");
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    setOutputsSafe();
    estop_latched = true;
    fault_code = "ESTOP_LATCHED";
    sendAck(node_serial, cmd.id, cmd.verb, "REBOOT_REQUIRED");
  } else if (strcmp(cmd.verb, "CLEAR_FAULT") == 0) {
    if (estop_latched) sendNack(node_serial, cmd.id, "ESTOP_REBOOT_REQUIRED");
    else if (!requireDisarmed(cmd)) return;
    else {
      fault_code = "NONE";
      consecutive_encoder_i2c_failures = 0;
      overcurrent_start_ms = 0;
      sendAck(node_serial, cmd.id, cmd.verb, "CLEARED");
    }
  } else if (strcmp(cmd.verb, "SET_ZERO") == 0) {
    if (!requireDisarmed(cmd)) return;
    sensor.update();
    zero_offset_raw_rad = (foc_ready && armed) ? motor.shaft_angle : sensor.getAngle();
    sendAck(node_serial, cmd.id, cmd.verb, "ANGLE_ZEROED");
  } else if (strcmp(cmd.verb, "SET_IQ") == 0) {
    int seq = 0;
    float value = 0.0f;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], seq) || !parseFloat(cmd.args[1], value)) {
      if (cmd.id > 0) sendNack(node_serial, cmd.id, "INVALID_SETPOINT");
      return;
    }
    if (!armed) {
      if (cmd.id > 0) sendNack(node_serial, cmd.id, "ARM_FIRST");
      return;
    }
    const uint32_t seq_u = static_cast<uint32_t>(seq);
    if (seq_u < last_command_seq && last_command_seq - seq_u < 0x80000000UL) {
      if (cmd.id > 0) sendNack(node_serial, cmd.id, "STALE_SEQUENCE");
      return;
    }
    last_command_seq = seq_u;
    target_iq_user_a = clampSymmetric(value, config.max_current_a);
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb, "SET");
  } else if (strcmp(cmd.verb, "GET_CONFIG") == 0) {
    node_serial.print("MKS_CONFIG,");
    node_serial.print(config.supply_voltage_v, 4); node_serial.print(',');
    node_serial.print(config.driver_voltage_limit_v, 4); node_serial.print(',');
    node_serial.print(config.alignment_voltage_v, 4); node_serial.print(',');
    node_serial.print(config.max_current_a, 4); node_serial.print(',');
    node_serial.print(config.motor_current_rating_a, 4); node_serial.print(',');
    node_serial.print(config.max_velocity_rad_s, 4); node_serial.print(',');
    node_serial.print(config.uart_rx_pin); node_serial.print(',');
    node_serial.print(config.uart_tx_pin); node_serial.print(',');
    node_serial.print(config.hardware_enable_pin); node_serial.print(',');
    node_serial.print(config.hardware_enable_active_level); node_serial.print(',');
    node_serial.println(NODE_BAUD);
    if (cmd.id > 0) sendAck(node_serial, cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "SET_UART_PINS") == 0) {
    if (!requireDisarmed(cmd)) return;
    int rx_pin = -1, tx_pin = -1;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], rx_pin) || !parseInt(cmd.args[1], tx_pin)) {
      sendNack(node_serial, cmd.id, "INVALID_UART_PINS");
      return;
    }
    if (rx_pin == tx_pin || !uartPinAllowed(rx_pin) || !uartPinAllowed(tx_pin)) {
      sendNack(node_serial, cmd.id, "UART_PIN_CONFLICT_OR_RESERVED");
      return;
    }
    config.uart_rx_pin = rx_pin;
    config.uart_tx_pin = tx_pin;
    if (calibration_store.saveSettings(config)) {
      sendAck(node_serial, cmd.id, cmd.verb, "SAVED_REBOOT_AND_REWIRE_REQUIRED");
    } else {
      sendNack(node_serial, cmd.id, "UART_SAVE_FAILED");
    }
  } else if (strcmp(cmd.verb, "SET_HW_ENABLE") == 0) {
    if (!requireDisarmed(cmd)) return;
    int pin = -1, active_level = 1;
    if (cmd.arg_count < 2 || !parseInt(cmd.args[0], pin) || !parseInt(cmd.args[1], active_level)) {
      sendNack(node_serial, cmd.id, "INVALID_HW_ENABLE");
      return;
    }
    if (pin >= 0 && (!uartPinAllowed(pin) || pin == config.uart_rx_pin || pin == config.uart_tx_pin)) {
      sendNack(node_serial, cmd.id, "HW_ENABLE_PIN_CONFLICT_OR_RESERVED");
      return;
    }
    config.hardware_enable_pin = pin;
    config.hardware_enable_active_level = active_level ? 1 : 0;
    if (calibration_store.saveSettings(config)) {
      sendAck(node_serial, cmd.id, cmd.verb, "SAVED_REBOOT_REQUIRED");
    } else {
      sendNack(node_serial, cmd.id, "HW_ENABLE_SAVE_FAILED");
    }
  } else if (strcmp(cmd.verb, "SET_POWER") == 0) {
    if (!requireDisarmed(cmd)) return;
    float supply = 0.0f, limit = 0.0f, align = 0.0f;
    if (cmd.arg_count < 3 || !parseFloat(cmd.args[0], supply) ||
        !parseFloat(cmd.args[1], limit) || !parseFloat(cmd.args[2], align)) {
      sendNack(node_serial, cmd.id, "INVALID_POWER");
      return;
    }
    config.supply_voltage_v = supply;
    config.driver_voltage_limit_v = limit;
    config.alignment_voltage_v = align;
    applyConfigToRuntime();
    sendAck(node_serial, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_HARD_LIMITS") == 0) {
    if (!requireDisarmed(cmd)) return;
    float values[6];
    if (cmd.arg_count < 6) { sendNack(node_serial, cmd.id, "LIMITS_REQUIRE_6_ARGS"); return; }
    for (int i = 0; i < 6; ++i) {
      if (!parseFloat(cmd.args[i], values[i])) { sendNack(node_serial, cmd.id, "INVALID_LIMITS"); return; }
    }
    const float new_min = clampFloat(values[2], -1000.0f, 1000.0f);
    const float new_max = clampFloat(values[3], -1000.0f, 1000.0f);
    if (new_min >= new_max) {
      sendNack(node_serial, cmd.id, "POSITION_RANGE_INVALID");
      return;
    }
    config.max_current_a = values[0];
    config.max_velocity_rad_s = values[1];
    config.min_position_rad = new_min;
    config.max_position_rad = new_max;
    config.current_slew_a_s = values[4];
    config.motor_current_rating_a = values[5];
    applyConfigToRuntime();
    sendAck(node_serial, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_CURRENT_PI") == 0) {
    if (!requireDisarmed(cmd)) return;
    float p = 0.0f, i = 0.0f;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], p) || !parseFloat(cmd.args[1], i)) {
      sendNack(node_serial, cmd.id, "INVALID_CURRENT_PI");
      return;
    }
    config.current_p = clampFloat(p, 0.0f, 20.0f);
    config.current_i = clampFloat(i, 0.0f, 2000.0f);
    applyConfigToRuntime();
    sendAck(node_serial, cmd.id, cmd.verb, "UPDATED_RAM");
  } else if (strcmp(cmd.verb, "SET_MOTOR") == 0) {
    if (!requireDisarmed(cmd)) return;
    float kt = 0.0f;
    int sign = 1;
    if (cmd.arg_count < 2 || !parseFloat(cmd.args[0], kt) || !parseInt(cmd.args[1], sign)) {
      sendNack(node_serial, cmd.id, "INVALID_MOTOR_CONFIG");
      return;
    }
    config.torque_constant_nm_a = clampFloat(kt, 0.0f, 10.0f);
    config.user_direction_sign = sign < 0 ? -1 : 1;
    sendAck(node_serial, cmd.id, cmd.verb, "UPDATED_RAM");
  } else {
    sendNack(node_serial, cmd.id, "UNKNOWN_COMMAND");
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
  if (!hardwareEnableActive()) {
    latchFault("HW_ENABLE_LOST");
    return;
  }
  const float velocity = relativeVelocityRadS();
  const float angle = relativeAngleRad();
  const float iq_user = static_cast<float>(config.user_direction_sign) * motor.current.q;

  if (now - last_master_contact_ms > NODE_WATCHDOG_MS) {
    latchFault("MASTER_TIMEOUT");
    return;
  }
  if (fabsf(velocity) > config.max_velocity_rad_s) {
    latchFault("OVERSPEED");
    return;
  }
  if (angle < config.min_position_rad || angle > config.max_position_rad) {
    latchFault("POSITION_LIMIT");
    return;
  }
  if (fabsf(iq_user) > config.max_current_a * 1.25f) {
    if (overcurrent_start_ms == 0) overcurrent_start_ms = now;
    if (now - overcurrent_start_ms >= OVERCURRENT_DEBOUNCE_MS) {
      latchFault("OVERCURRENT");
      return;
    }
  } else {
    overcurrent_start_ms = 0;
  }
  if (consecutive_encoder_i2c_failures >= 3) {
    latchFault("ENCODER_I2C", encoder_health);
  }
}

}  // namespace

void setup() {
  pinMode(M0_ENABLE, OUTPUT);
  pinMode(M1_ENABLE, OUTPUT);
  digitalWrite(M0_ENABLE, LOW);
  digitalWrite(M1_ENABLE, LOW);
  analogReadResolution(12);

  Serial.begin(USB_DEBUG_BAUD);
  calibration_valid = calibration_store.load(config);
  config.valid = calibration_valid;
  applyConfigToRuntime();
  configureHardwareEnableInput();
  node_serial.begin(NODE_BAUD, SERIAL_8N1, config.uart_rx_pin, config.uart_tx_pin);
  delay(250);

  encoder_bus.begin(M0_SDA, M0_SCL, 400000UL);
  sensor.init(&encoder_bus);
  sensor.update();
  zero_offset_raw_rad = sensor.getAngle();
  probeAs5600();
  last_master_contact_ms = millis();

  sendHello();
  sendEventBoth("INFO", "BOOT_SAFE", calibration_valid
      ? "CAL_FOUND;AUTO_INIT_NO_ALIGNMENT;M0_DISABLED;M1_DISABLED"
      : "NO_CAL;COMMISSIONING_REQUIRED;M0_DISABLED;M1_DISABLED");

  if (calibration_valid) {
    delay(100);
    initializeFoc(true);
  }
}

void loop() {
  char* line = nullptr;
  while (line_reader.poll(node_serial, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) processCommand(cmd);
    else sendEvent(node_serial, "WARN", "BAD_COMMAND");
  }
  if (line_reader.takeOverflowFlag()) sendEvent(node_serial, "WARN", "RX_OVERFLOW");

  const uint32_t now_ms = millis();
  if (foc_ready && armed) {
    const uint32_t foc_start_us = micros();
    motor.loopFOC();
    loopfoc_time_us = micros() - foc_start_us;
    updateTargetSlew();
    const float physical_iq = static_cast<float>(config.user_direction_sign) * applied_iq_user_a;
    motor.move(physical_iq);
  } else {
    sensor.update();
  }

  if (now_ms - last_encoder_probe_ms >= ENCODER_PROBE_PERIOD_MS) {
    last_encoder_probe_ms = now_ms;
    if (!probeAs5600()) {
      if (consecutive_encoder_i2c_failures < 255) ++consecutive_encoder_i2c_failures;
    } else {
      consecutive_encoder_i2c_failures = 0;
    }
  }

  runLocalSafety();

  if (telemetry_enabled && now_ms - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now_ms;
    publishTelemetry();
  }
}
