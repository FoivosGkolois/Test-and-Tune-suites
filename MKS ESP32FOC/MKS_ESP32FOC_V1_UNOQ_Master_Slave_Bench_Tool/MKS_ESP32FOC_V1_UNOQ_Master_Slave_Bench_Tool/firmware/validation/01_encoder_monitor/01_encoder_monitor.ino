#include <Arduino.h>
#include <Wire.h>

#include "suite_common.h"

using namespace mks_suite;

namespace {
constexpr char STAGE[] = "ENCODER";
constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t AS5600_STATUS_REGISTER = 0x0B;
constexpr uint8_t AS5600_RAW_ANGLE_MSB = 0x0C;
constexpr int M0_ENABLE_PIN = 22;
constexpr int M1_ENABLE_PIN = 12;
constexpr int M0_SDA_PIN = 19;
constexpr int M0_SCL_PIN = 18;
constexpr uint32_t I2C_CLOCK_HZ = 400000;
constexpr float TWO_PI_F = 6.2831853071795864769f;

TwoWire encoder_bus(0);
LineReader line_reader;
bool telemetry_enabled = false;
bool estop_latched = false;
uint32_t last_telemetry_ms = 0;
uint32_t sample_index = 0;
uint16_t raw_angle = 0;
uint8_t magnet_status = 0;
bool sensor_ok = false;
float angle_rad = NAN;
float velocity_rad_s = NAN;
float previous_angle_rad = NAN;
uint32_t previous_angle_us = 0;
const char* fault_code = "NONE";

bool readRegister(uint8_t reg, uint8_t* data, size_t length) {
  encoder_bus.beginTransmission(AS5600_ADDRESS);
  encoder_bus.write(reg);
  if (encoder_bus.endTransmission(false) != 0) {
    return false;
  }
  const size_t received = encoder_bus.requestFrom(static_cast<int>(AS5600_ADDRESS),
                                                   static_cast<int>(length),
                                                   static_cast<int>(true));
  if (received != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    data[i] = static_cast<uint8_t>(encoder_bus.read());
  }
  return true;
}

void updateEncoder() {
  uint8_t angle_bytes[2] = {0, 0};
  uint8_t status_byte = 0;
  const bool angle_ok = readRegister(AS5600_RAW_ANGLE_MSB, angle_bytes, 2);
  const bool status_ok = readRegister(AS5600_STATUS_REGISTER, &status_byte, 1);
  sensor_ok = angle_ok && status_ok;
  if (!sensor_ok) {
    fault_code = "AS5600_I2C";
    angle_rad = NAN;
    velocity_rad_s = NAN;
    return;
  }

  raw_angle = static_cast<uint16_t>(((angle_bytes[0] & 0x0FU) << 8U) | angle_bytes[1]);
  magnet_status = status_byte;
  angle_rad = static_cast<float>(raw_angle) * TWO_PI_F / 4096.0f;
  const uint32_t now_us = micros();
  if (isfinite(previous_angle_rad) && previous_angle_us != 0U) {
    const float dt = static_cast<float>(now_us - previous_angle_us) * 1.0e-6f;
    if (dt > 0.0001f && dt < 0.5f) {
      float delta = angle_rad - previous_angle_rad;
      if (delta > 3.14159265f) delta -= TWO_PI_F;
      if (delta < -3.14159265f) delta += TWO_PI_F;
      velocity_rad_s = delta / dt;
    }
  }
  previous_angle_rad = angle_rad;
  previous_angle_us = now_us;
  fault_code = strcmp(magnetStatusName(magnet_status), "OK") == 0 ? "NONE" : "MAGNET_RANGE";
}

const char* stateName() {
  if (estop_latched) return "ESTOP";
  if (!sensor_ok) return "SENSOR_ERROR";
  if (strcmp(magnetStatusName(magnet_status), "OK") != 0) return "MAGNET_WARNING";
  return "READY";
}

void processCommand(ParsedCommand& cmd) {
  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello(STAGE, "PASSIVE;AS5600;NO_MOTOR_OUTPUT");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STATUS") == 0) {
    sendStatus(STAGE, stateName(), false, false, fault_code,
               "pins=sda19;scl18;enable22_low");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0) {
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    estop_latched = true;
    sendAck(cmd.id, cmd.verb, "LATCHED_UNTIL_REBOOT");
  } else if (strcmp(cmd.verb, "DISABLE") == 0) {
    sendAck(cmd.id, cmd.verb, "ALREADY_PASSIVE");
  } else {
    sendNack(cmd.id, "UNSUPPORTED_IN_ENCODER_STAGE");
  }
}

void publishTelemetry() {
  TelemetryFrame frame;
  frame.stage = STAGE;
  frame.sample_index = sample_index++;
  frame.timestamp_ms = millis();
  frame.state = stateName();
  frame.raw_angle = sensor_ok ? static_cast<int>(raw_angle) : -1;
  frame.magnet = sensor_ok ? magnetStatusName(magnet_status) : "I2C_ERROR";
  frame.angle_rad = angle_rad;
  frame.velocity_rad_s = velocity_rad_s;
  frame.fault = fault_code;
  sendTelemetry(frame);
}
}  // namespace

void setup() {
  pinMode(M0_ENABLE_PIN, OUTPUT);
  pinMode(M1_ENABLE_PIN, OUTPUT);
  digitalWrite(M0_ENABLE_PIN, LOW);
  digitalWrite(M1_ENABLE_PIN, LOW);

  Serial.begin(SERIAL_BAUD);
  delay(300);
  encoder_bus.begin(M0_SDA_PIN, M0_SCL_PIN, I2C_CLOCK_HZ);
  updateEncoder();
  sendHello(STAGE, "PASSIVE;AS5600;NO_MOTOR_OUTPUT");
  sendEvent("INFO", "BOOT_SAFE", "M0_ENABLE=LOW;M1_ENABLE=LOW");
}

void loop() {
  updateEncoder();

  char* line = nullptr;
  while (line_reader.poll(Serial, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) {
      processCommand(cmd);
    } else {
      sendEvent("WARN", "BAD_COMMAND");
    }
  }
  if (line_reader.takeOverflowFlag()) {
    sendEvent("WARN", "RX_OVERFLOW");
  }

  const uint32_t now = millis();
  if (telemetry_enabled && now - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now;
    publishTelemetry();
  }
}
