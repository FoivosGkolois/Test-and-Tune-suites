#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>

#include "suite_common.h"

using namespace mks_suite;

namespace {
constexpr char STAGE[] = "VOLTAGE_FOC";
constexpr bool USE_CURRENT_CONTROL = false;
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
constexpr uint8_t AS5600_RAW_ANGLE_MSB = 0x0C;
constexpr float SUPPLY_VOLTAGE_V = 12.0f;
constexpr float ALIGNMENT_VOLTAGE_V = 2.0f;
constexpr float MOTOR_VOLTAGE_LIMIT_V = 2.0f;
constexpr float MAX_VOLTAGE_TARGET_V = 1.0f;
constexpr float MAX_CURRENT_TARGET_A = 0.30f;
constexpr float MOTOR_CURRENT_LIMIT_A = 0.50f;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMPLIFIER_GAIN = 50.0f;
constexpr float DEFAULT_CURRENT_P = 2.0f;
constexpr float DEFAULT_CURRENT_I = 200.0f;

TwoWire encoder_bus(0);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, M0_ENABLE);
BLDCMotor motor(MOTOR_POLE_PAIRS);
InlineCurrentSense current_sense(SHUNT_OHM, AMPLIFIER_GAIN, CURRENT_A_PIN, CURRENT_B_PIN);
LineReader line_reader;

bool telemetry_enabled = false;
bool foc_ready = false;
bool motor_enabled = false;
bool estop_latched = false;
bool init_attempted = false;
float target = 0.0f;
float current_p = DEFAULT_CURRENT_P;
float current_i = DEFAULT_CURRENT_I;
const char* fault_code = "NONE";
uint32_t last_host_contact_ms = 0;
uint32_t last_telemetry_ms = 0;
uint32_t sample_index = 0;
uint16_t raw_angle = 0;
uint8_t magnet_status = 0;
bool raw_sensor_ok = false;

bool readRegister(uint8_t reg, uint8_t* data, size_t length) {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  encoder_bus.write(reg);
  if (encoder_bus.endTransmission(false) != 0) return false;
  const size_t received = encoder_bus.requestFrom(static_cast<int>(AS5600_ADDRESS),
                                                   static_cast<int>(length),
                                                   static_cast<int>(true));
  if (received != length) return false;
  for (size_t i = 0; i < length; ++i) data[i] = static_cast<uint8_t>(encoder_bus.read());
  return true;
}

void updateRawSensorStatus() {
  uint8_t angle_bytes[2] = {0, 0};
  uint8_t status = 0;
  raw_sensor_ok = readRegister(AS5600_RAW_ANGLE_MSB, angle_bytes, 2) &&
                  readRegister(AS5600_STATUS_REGISTER, &status, 1);
  if (raw_sensor_ok) {
    raw_angle = static_cast<uint16_t>(((angle_bytes[0] & 0x0FU) << 8U) | angle_bytes[1]);
    magnet_status = status;
  }
}

void disableMotor(const char* reason = nullptr) {
  target = 0.0f;
  if (foc_ready) {
    motor.move(0.0f);
    motor.disable();
  } else {
    driver.disable();
  }
  motor_enabled = false;
  if (reason != nullptr) sendEvent("WARN", "MOTOR_DISABLED", reason);
}

const char* stateName() {
  if (estop_latched) return "ESTOP";
  if (strcmp(fault_code, "NONE") != 0) return "FAULT";
  if (motor_enabled) return "ENABLED";
  if (foc_ready) return "FOC_READY";
  if (init_attempted) return "INIT_FAILED";
  return "SAFE_IDLE";
}

bool initializeFocOnce() {
  if (foc_ready) return true;
  if (strcmp(fault_code, "NONE") != 0) return false;
  if (init_attempted) return false;
  init_attempted = true;
  sendEvent("INFO", "FOC_INIT_BEGIN", "MOTOR_WILL_ALIGN");

  motor.PID_current_q.P = current_p;
  motor.PID_current_q.I = current_i;
  motor.PID_current_d.P = current_p;
  motor.PID_current_d.I = current_i;
  motor.LPF_current_q.Tf = 0.002f;
  motor.LPF_current_d.Tf = 0.002f;

  if (!motor.init()) {
    fault_code = "MOTOR_INIT";
    disableMotor();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }
  if (!motor.initFOC()) {
    fault_code = "FOC_ALIGNMENT";
    disableMotor();
    sendEvent("ERROR", "FOC_INIT_FAILED", fault_code);
    return false;
  }

  foc_ready = true;
  fault_code = "NONE";
  disableMotor();
  if (USE_CURRENT_CONTROL) {
    char detail[128];
    snprintf(detail, sizeof(detail), "gain_a=%.6f;gain_b=%.6f;pinA=%d;pinB=%d",
             current_sense.gain_a, current_sense.gain_b,
             current_sense.pinA, current_sense.pinB);
    sendEvent("INFO", "CURRENT_SENSE_ALIGNED", detail);
  }
  sendEvent("INFO", "FOC_INIT_OK", USE_CURRENT_CONTROL ? "MODE=FOC_CURRENT" : "MODE=VOLTAGE");
  return true;
}

void sendDetailedStatus() {
  char detail[180];
  const float max_target = USE_CURRENT_CONTROL ? MAX_CURRENT_TARGET_A : MAX_VOLTAGE_TARGET_V;
  snprintf(detail, sizeof(detail),
           "mode=%s;max_target=%.3f;supply=%.1f;vlimit=%.1f;align=%.1f;pp=%d;P=%.3f;I=%.3f",
           USE_CURRENT_CONTROL ? "foc_current_A" : "voltage_V",
           max_target, SUPPLY_VOLTAGE_V, MOTOR_VOLTAGE_LIMIT_V,
           ALIGNMENT_VOLTAGE_V, MOTOR_POLE_PAIRS, current_p, current_i);
  sendStatus(STAGE, stateName(), motor_enabled, foc_ready, fault_code, detail);
}

void processCommand(ParsedCommand& cmd) {
  last_host_contact_ms = millis();

  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello(STAGE, USE_CURRENT_CONTROL ? "ACTIVE;FOC_CURRENT;WATCHDOG;ESTOP" : "ACTIVE;VOLTAGE_FOC;WATCHDOG;ESTOP");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STATUS") == 0) {
    sendDetailedStatus();
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0) {
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "INIT_FOC") == 0) {
    if (estop_latched) {
      sendNack(cmd.id, "ESTOP_LATCHED_REBOOT_REQUIRED");
    } else if (initializeFocOnce()) {
      sendAck(cmd.id, cmd.verb, "READY_DISABLED");
    } else {
      sendNack(cmd.id, fault_code);
    }
  } else if (strcmp(cmd.verb, "ENABLE") == 0) {
    if (estop_latched) {
      sendNack(cmd.id, "ESTOP_LATCHED_REBOOT_REQUIRED");
    } else if (strcmp(fault_code, "NONE") != 0) {
      sendNack(cmd.id, fault_code);
    } else if (!foc_ready) {
      sendNack(cmd.id, "FOC_NOT_READY");
    } else {
      target = 0.0f;
      motor.enable();
      motor_enabled = true;
      last_host_contact_ms = millis();
      sendAck(cmd.id, cmd.verb, "TARGET_ZERO");
      sendEvent("INFO", "MOTOR_ENABLED", "TARGET_ZERO");
    }
  } else if (strcmp(cmd.verb, "DISABLE") == 0) {
    disableMotor("HOST_COMMAND");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    disableMotor("ESTOP");
    estop_latched = true;
    fault_code = "ESTOP_LATCHED";
    sendAck(cmd.id, cmd.verb, "LATCHED_UNTIL_REBOOT");
  } else if (strcmp(cmd.verb, "SET_TARGET") == 0) {
    float requested = 0.0f;
    if (!motor_enabled) {
      sendNack(cmd.id, "MOTOR_NOT_ENABLED");
    } else if (cmd.arg_count < 1 || !parseFiniteFloat(cmd.args[0], requested)) {
      sendNack(cmd.id, "INVALID_TARGET");
    } else {
      const float limit = USE_CURRENT_CONTROL ? MAX_CURRENT_TARGET_A : MAX_VOLTAGE_TARGET_V;
      target = clampFloat(requested, -limit, limit);
      sendAck(cmd.id, cmd.verb, fabsf(target - requested) > 1.0e-6f ? "CLAMPED" : "OK");
    }
  } else if (strcmp(cmd.verb, "SET_PID") == 0) {
    float requested_p = 0.0f;
    float requested_i = 0.0f;
    if (!USE_CURRENT_CONTROL) {
      sendNack(cmd.id, "CURRENT_PID_NOT_AVAILABLE");
    } else if (motor_enabled) {
      sendNack(cmd.id, "DISABLE_MOTOR_FIRST");
    } else if (cmd.arg_count < 2 || !parseFiniteFloat(cmd.args[0], requested_p) ||
               !parseFiniteFloat(cmd.args[1], requested_i)) {
      sendNack(cmd.id, "INVALID_PID");
    } else {
      current_p = clampFloat(requested_p, 0.0f, 10.0f);
      current_i = clampFloat(requested_i, 0.0f, 1000.0f);
      motor.PID_current_q.P = current_p;
      motor.PID_current_q.I = current_i;
      motor.PID_current_d.P = current_p;
      motor.PID_current_d.I = current_i;
      sendAck(cmd.id, cmd.verb, "UPDATED");
    }
  } else {
    sendNack(cmd.id, "UNKNOWN_COMMAND");
  }
}

void publishTelemetry() {
  updateRawSensorStatus();
  PhaseCurrent_s phase = {NAN, NAN, NAN};
  float iq = NAN;
  float id = NAN;
  if (USE_CURRENT_CONTROL) {
    phase = current_sense.getPhaseCurrents();
    if (foc_ready) {
      iq = motor.current.q;
      id = motor.current.d;
    }
  }

  TelemetryFrame frame;
  frame.stage = STAGE;
  frame.sample_index = sample_index++;
  frame.timestamp_ms = millis();
  frame.state = stateName();
  frame.enabled = motor_enabled;
  frame.foc_ready = foc_ready;
  frame.angle_rad = motor_enabled ? motor.shaft_angle : sensor.getAngle();
  frame.velocity_rad_s = motor_enabled ? motor.shaft_velocity : sensor.getVelocity();
  frame.raw_angle = raw_sensor_ok ? static_cast<int>(raw_angle) : -1;
  frame.magnet = raw_sensor_ok ? magnetStatusName(magnet_status) : "I2C_ERROR";
  frame.adc_a_raw = USE_CURRENT_CONTROL ? analogRead(CURRENT_A_PIN) : -1;
  frame.adc_b_raw = USE_CURRENT_CONTROL ? analogRead(CURRENT_B_PIN) : -1;
  frame.ia_A = phase.a;
  frame.ib_A = phase.b;
  frame.ic_A = phase.c;
  frame.iq_A = iq;
  frame.id_A = id;
  frame.target = target;
  frame.fault = fault_code;
  frame.loop_us = foc_ready ? motor.loopfoc_time_us : 0;
  sendTelemetry(frame);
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
  updateRawSensorStatus();

  driver.voltage_power_supply = SUPPLY_VOLTAGE_V;
  driver.voltage_limit = MOTOR_VOLTAGE_LIMIT_V;
  if (!driver.init()) {
    fault_code = "DRIVER_INIT";
  }
  driver.disable();

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  motor.voltage_sensor_align = ALIGNMENT_VOLTAGE_V;
  motor.voltage_limit = MOTOR_VOLTAGE_LIMIT_V;
  motor.current_limit = MOTOR_CURRENT_LIMIT_A;
  motor.controller = MotionControlType::torque;

  if (USE_CURRENT_CONTROL) {
    current_sense.linkDriver(&driver);
    if (!current_sense.init()) {
      fault_code = "CURRENT_SENSE_INIT";
    } else {
      motor.linkCurrentSense(&current_sense);
    }
    motor.torque_controller = TorqueControlType::foc_current;
    motor.PID_current_q.P = current_p;
    motor.PID_current_q.I = current_i;
    motor.PID_current_d.P = current_p;
    motor.PID_current_d.I = current_i;
    motor.LPF_current_q.Tf = 0.002f;
    motor.LPF_current_d.Tf = 0.002f;
  } else {
    motor.torque_controller = TorqueControlType::voltage;
  }

  driver.disable();
  last_host_contact_ms = millis();
  sendHello(STAGE, USE_CURRENT_CONTROL ? "ACTIVE;FOC_CURRENT;WATCHDOG;ESTOP" : "ACTIVE;VOLTAGE_FOC;WATCHDOG;ESTOP");
  sendEvent("INFO", "BOOT_SAFE", "MOTOR_DISABLED;TARGET_ZERO");
}

void loop() {
  char* line = nullptr;
  while (line_reader.poll(Serial, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) processCommand(cmd);
    else sendEvent("WARN", "BAD_COMMAND");
  }
  if (line_reader.takeOverflowFlag()) sendEvent("WARN", "RX_OVERFLOW");

  if (motor_enabled) {
    const uint32_t now = millis();
    if (now - last_host_contact_ms > HOST_TIMEOUT_MS) {
      fault_code = "HOST_TIMEOUT";
      disableMotor("HOST_TIMEOUT");
    } else {
      motor.loopFOC();
      motor.move(target);
    }
  } else {
    sensor.update();
  }

  const uint32_t now = millis();
  if (telemetry_enabled && now - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now;
    publishTelemetry();
  }
}
