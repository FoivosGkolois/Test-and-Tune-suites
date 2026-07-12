#include <Arduino.h>
#include <Wire.h>

#include "src/as5600_encoder_service.h"
#include "src/config.h"
#include "src/sensor_readout.h"

namespace {

constexpr const char* DIAGNOSTIC_NAME = "SENSOR_STABILITY_RESCUE";
constexpr const char* DIAGNOSTIC_VERSION = "1.0";
constexpr const char* BASELINE_BRANCH = "rescue/sensor-stability-20260711";
constexpr const char* BASELINE_COMMIT = "9ef96555904102aca72d3b0fa4654ead71c4e5ba";
constexpr uint32_t SAMPLE_PERIOD_US_DIAG = 10000;
constexpr uint32_t BOOT_IDENTITY_PERIOD_MS = 1000;
constexpr size_t COMMAND_BUFFER_SIZE = 96;

constexpr uint8_t LSM6DSOX_REG_WHO_AM_I = 0x0F;
constexpr uint8_t LSM6DSOX_WHO_AM_I_VALUE = 0x6C;
constexpr uint8_t LSM6DSOX_REG_CTRL1_XL = 0x10;
constexpr uint8_t LSM6DSOX_REG_CTRL2_G = 0x11;
constexpr uint8_t LSM6DSOX_REG_CTRL3_C = 0x12;
constexpr uint8_t LSM6DSOX_REG_OUTX_L_G = 0x22;
constexpr uint8_t AS5600_REG_RAW_ANGLE_HIGH = 0x0C;

enum class DiagnosticMode : uint8_t {
  WAITING = 0,
  IMU_NO_RECOVERY,
  AS5600_NO_RECOVERY,
  BOTH_NO_RECOVERY,
  PRODUCTION_RECOVERY,
};

struct RawImuSample {
  bool ok = false;
  const char* reason = "unused";
  int16_t ax = 0;
  int16_t ay = 0;
  int16_t az = 0;
  int16_t gx = 0;
  int16_t gy = 0;
  int16_t gz = 0;
};

struct RawAs5600Sample {
  bool ok = false;
  const char* reason = "unused";
  uint16_t raw = 0;
};

struct SensorFailureTracker {
  uint32_t failed_reads = 0;
  uint32_t first_failure_us = 0;

  void update(bool read_ok, uint32_t timestamp_us) {
    if (read_ok) {
      return;
    }
    ++failed_reads;
    if (first_failure_us == 0) {
      first_failure_us = timestamp_us == 0 ? 1 : timestamp_us;
    }
  }
};

DiagnosticMode active_mode = DiagnosticMode::WAITING;
uint32_t sample_index = 0;
uint32_t last_sample_us = 0;
uint32_t previous_timestamp_us = 0;
uint32_t last_identity_ms = 0;
char command_buffer[COMMAND_BUFFER_SIZE] = {};
size_t command_length = 0;

bool thigh_configured = false;
bool shank_configured = false;
const char* thigh_startup_reason = "not_configured";
const char* shank_startup_reason = "not_configured";

SensorFailureTracker thigh_tracker;
SensorFailureTracker shank_tracker;
SensorFailureTracker as5600_tracker;

bool stringsEqual(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) {
    return false;
  }
  while (*a != '\0' && *b != '\0') {
    if (*a != *b) {
      return false;
    }
    ++a;
    ++b;
  }
  return *a == *b;
}

const char* modeName(DiagnosticMode mode) {
  switch (mode) {
    case DiagnosticMode::IMU_NO_RECOVERY:
      return "IMU_NO_RECOVERY";
    case DiagnosticMode::AS5600_NO_RECOVERY:
      return "AS5600_NO_RECOVERY";
    case DiagnosticMode::BOTH_NO_RECOVERY:
      return "BOTH_NO_RECOVERY";
    case DiagnosticMode::PRODUCTION_RECOVERY:
      return "PRODUCTION_RECOVERY";
    default:
      return "WAITING";
  }
}

DiagnosticMode parseMode(const char* text) {
  if (stringsEqual(text, "IMU_NO_RECOVERY")) {
    return DiagnosticMode::IMU_NO_RECOVERY;
  }
  if (stringsEqual(text, "AS5600_NO_RECOVERY")) {
    return DiagnosticMode::AS5600_NO_RECOVERY;
  }
  if (stringsEqual(text, "BOTH_NO_RECOVERY")) {
    return DiagnosticMode::BOTH_NO_RECOVERY;
  }
  if (stringsEqual(text, "PRODUCTION_RECOVERY")) {
    return DiagnosticMode::PRODUCTION_RECOVERY;
  }
  return DiagnosticMode::WAITING;
}

void printBootIdentity() {
  Serial.print("BOOT,name=");
  Serial.print(DIAGNOSTIC_NAME);
  Serial.print(",version=");
  Serial.print(DIAGNOSTIC_VERSION);
  Serial.print(",baseline_branch=");
  Serial.print(BASELINE_BRANCH);
  Serial.print(",baseline_commit=");
  Serial.print(BASELINE_COMMIT);
  Serial.println(",motor_output=disabled,q_voltage_cmd_V=0");
}

bool writeRegister(TwoWire& bus, uint8_t address, uint8_t reg, uint8_t value) {
  bus.beginTransmission(address);
  bus.write(reg);
  bus.write(value);
  return bus.endTransmission() == 0;
}

bool readRegisters(TwoWire& bus, uint8_t address, uint8_t start_reg,
                   uint8_t* buffer, uint8_t length, const char** reason) {
  bus.beginTransmission(address);
  bus.write(start_reg);
  if (bus.endTransmission(false) != 0) {
    *reason = "ack_failed";
    return false;
  }

  const uint8_t received = bus.requestFrom(address, length);
  if (received != length) {
    while (bus.available()) {
      (void)bus.read();
    }
    *reason = "short_read";
    return false;
  }

  for (uint8_t i = 0; i < length; ++i) {
    buffer[i] = bus.read();
  }
  *reason = "none";
  return true;
}

bool deviceResponds(TwoWire& bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

bool configureImuOnce(TwoWire& bus, uint8_t address, const char** reason) {
  if (!deviceResponds(bus, address)) {
    *reason = "ack_failed";
    return false;
  }

  uint8_t who = 0;
  const char* read_reason = "who_failed";
  if (!readRegisters(bus, address, LSM6DSOX_REG_WHO_AM_I, &who, 1, &read_reason) ||
      who != LSM6DSOX_WHO_AM_I_VALUE) {
    *reason = "who_failed";
    return false;
  }

  bool ok = true;
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL3_C, 0x44) && ok;
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL1_XL, 0x40) && ok;
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL2_G, 0x40) && ok;
  *reason = ok ? "none" : "config_failed";
  return ok;
}

int16_t int16LittleEndian(uint8_t low_byte, uint8_t high_byte) {
  return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << 8) | low_byte);
}

RawImuSample readImuNoRecovery(TwoWire& bus, uint8_t address,
                               bool configured, const char* startup_reason) {
  RawImuSample sample;
  if (!configured) {
    sample.reason = startup_reason;
    return sample;
  }

  uint8_t data[12] = {};
  const char* reason = "read_failed";
  if (!readRegisters(bus, address, LSM6DSOX_REG_OUTX_L_G, data, sizeof(data), &reason)) {
    sample.reason = reason;
    return sample;
  }

  sample.ok = true;
  sample.reason = "none";
  sample.gx = int16LittleEndian(data[0], data[1]);
  sample.gy = int16LittleEndian(data[2], data[3]);
  sample.gz = int16LittleEndian(data[4], data[5]);
  sample.ax = int16LittleEndian(data[6], data[7]);
  sample.ay = int16LittleEndian(data[8], data[9]);
  sample.az = int16LittleEndian(data[10], data[11]);
  return sample;
}

RawAs5600Sample readAs5600NoRecovery(TwoWire& bus) {
  RawAs5600Sample sample;
  uint8_t data[2] = {};
  const char* reason = "read_failed";
  if (!readRegisters(bus, exo::I2C_ADDRESS_AS5600, AS5600_REG_RAW_ANGLE_HIGH,
                     data, sizeof(data), &reason)) {
    sample.reason = reason;
    return sample;
  }
  if ((data[0] & 0xF0) != 0) {
    sample.reason = "invalid_raw";
    return sample;
  }
  sample.ok = true;
  sample.reason = "none";
  sample.raw = static_cast<uint16_t>(((data[0] & 0x0F) << 8) | data[1]);
  return sample;
}

bool rawReadSucceeded(bool ok, const char* reason) {
  return ok && stringsEqual(reason, "none");
}

void initializeSelectedMode(DiagnosticMode mode) {
  // Hardware safety invariant: the motor driver enable remains LOW and no motor code is initialized.
  pinMode(exo::PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(exo::PIN_MOTOR_ENABLE, LOW);

  if (mode == DiagnosticMode::IMU_NO_RECOVERY ||
      mode == DiagnosticMode::BOTH_NO_RECOVERY) {
    Wire1.begin();
#if defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_AVR) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32)
    Wire1.setWireTimeout(exo::WIRE1_I2C_TIMEOUT_US, true);
#endif
    thigh_configured = configureImuOnce(
        Wire1, exo::I2C_ADDRESS_THIGH_IMU, &thigh_startup_reason);
    shank_configured = configureImuOnce(
        Wire1, exo::I2C_ADDRESS_SHANK_IMU, &shank_startup_reason);
  }

  if (mode == DiagnosticMode::AS5600_NO_RECOVERY ||
      mode == DiagnosticMode::BOTH_NO_RECOVERY) {
    Wire.begin();
#if defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_AVR) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32)
    Wire.setWireTimeout(exo::WIRE1_I2C_TIMEOUT_US, true);
#endif
  }

  if (mode == DiagnosticMode::PRODUCTION_RECOVERY) {
    exo::initializeSensorReadout();
  }

  active_mode = mode;
  sample_index = 0;
  previous_timestamp_us = 0;
  last_sample_us = micros();
  thigh_tracker = SensorFailureTracker();
  shank_tracker = SensorFailureTracker();
  as5600_tracker = SensorFailureTracker();
}

void printModeAck(DiagnosticMode mode) {
  Serial.print("ACK,MODE,");
  Serial.print(modeName(mode));
  Serial.print(",motor_output=disabled,q_voltage_cmd_V=0");
  if (mode == DiagnosticMode::IMU_NO_RECOVERY ||
      mode == DiagnosticMode::BOTH_NO_RECOVERY) {
    Serial.print(",thigh_configured=");
    Serial.print(thigh_configured ? 1 : 0);
    Serial.print(",thigh_reason=");
    Serial.print(thigh_startup_reason);
    Serial.print(",shank_configured=");
    Serial.print(shank_configured ? 1 : 0);
    Serial.print(",shank_reason=");
    Serial.print(shank_startup_reason);
  }
  Serial.println();
}

void handleCommand(const char* command) {
  if (stringsEqual(command, "HELLO")) {
    printBootIdentity();
    return;
  }

  constexpr const char* prefix = "MODE,";
  size_t i = 0;
  while (prefix[i] != '\0' && command[i] == prefix[i]) {
    ++i;
  }
  if (prefix[i] != '\0') {
    Serial.print("NACK,COMMAND,unknown=");
    Serial.println(command);
    return;
  }

  if (active_mode != DiagnosticMode::WAITING) {
    Serial.println("NACK,MODE,already_selected,power_cycle_required=1");
    return;
  }

  const DiagnosticMode requested = parseMode(command + i);
  if (requested == DiagnosticMode::WAITING) {
    Serial.print("NACK,MODE,invalid=");
    Serial.println(command + i);
    return;
  }

  initializeSelectedMode(requested);
  printModeAck(requested);
}

void serviceCommands() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      command_buffer[command_length] = '\0';
      if (command_length > 0) {
        handleCommand(command_buffer);
      }
      command_length = 0;
      continue;
    }
    if (command_length + 1 < COMMAND_BUFFER_SIZE) {
      command_buffer[command_length++] = c;
    } else {
      command_length = 0;
      Serial.println("NACK,COMMAND,line_too_long");
    }
  }
}

void printImuFields(const char* prefix, int ok_value, const char* reason,
                    const RawImuSample& sample, const SensorFailureTracker& tracker) {
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_ok=");
  Serial.print(ok_value);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_reason=");
  Serial.print(reason);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_ax=");
  Serial.print(sample.ax);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_ay=");
  Serial.print(sample.ay);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_az=");
  Serial.print(sample.az);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_gx=");
  Serial.print(sample.gx);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_gy=");
  Serial.print(sample.gy);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_gz=");
  Serial.print(sample.gz);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_failed_reads=");
  Serial.print(tracker.failed_reads);
  Serial.print(',');
  Serial.print(prefix);
  Serial.print("_first_failure_us=");
  Serial.print(tracker.first_failure_us);
}

RawImuSample fromProductionImu(const exo::ImuMeasurement& measurement) {
  RawImuSample sample;
  sample.ok = measurement.ok;
  sample.reason = measurement.failure_reason;
  sample.ax = measurement.ax_raw;
  sample.ay = measurement.ay_raw;
  sample.az = measurement.az_raw;
  sample.gx = measurement.gx_raw;
  sample.gy = measurement.gy_raw;
  sample.gz = measurement.gz_raw;
  return sample;
}

void acquireAndPrintSample() {
  const uint32_t timestamp_us = micros();
  const uint32_t interval_us = previous_timestamp_us == 0
                                   ? 0
                                   : static_cast<uint32_t>(timestamp_us - previous_timestamp_us);
  previous_timestamp_us = timestamp_us;

  RawImuSample thigh;
  RawImuSample shank;
  RawAs5600Sample encoder;
  int thigh_ok_value = -1;
  int shank_ok_value = -1;
  int as5600_ok_value = -1;

  if (active_mode == DiagnosticMode::IMU_NO_RECOVERY ||
      active_mode == DiagnosticMode::BOTH_NO_RECOVERY) {
    thigh = readImuNoRecovery(
        Wire1, exo::I2C_ADDRESS_THIGH_IMU, thigh_configured, thigh_startup_reason);
    shank = readImuNoRecovery(
        Wire1, exo::I2C_ADDRESS_SHANK_IMU, shank_configured, shank_startup_reason);
    thigh_ok_value = thigh.ok ? 1 : 0;
    shank_ok_value = shank.ok ? 1 : 0;
    thigh_tracker.update(rawReadSucceeded(thigh.ok, thigh.reason), timestamp_us);
    shank_tracker.update(rawReadSucceeded(shank.ok, shank.reason), timestamp_us);
  }

  if (active_mode == DiagnosticMode::AS5600_NO_RECOVERY ||
      active_mode == DiagnosticMode::BOTH_NO_RECOVERY) {
    encoder = readAs5600NoRecovery(Wire);
    as5600_ok_value = encoder.ok ? 1 : 0;
    as5600_tracker.update(rawReadSucceeded(encoder.ok, encoder.reason), timestamp_us);
  }

  if (active_mode == DiagnosticMode::PRODUCTION_RECOVERY) {
    const exo::SensorMeasurements measurements = exo::readSensors(sample_index);
    thigh = fromProductionImu(measurements.thigh_imu);
    shank = fromProductionImu(measurements.shank_imu);
    const exo::As5600EncoderSnapshot frame_encoder = exo::getLastAs5600FrameResult();
    encoder.ok = frame_encoder.ok;
    encoder.reason = frame_encoder.failure_reason;
    encoder.raw = frame_encoder.raw_angle;
    thigh_ok_value = thigh.ok ? 1 : 0;
    shank_ok_value = shank.ok ? 1 : 0;
    as5600_ok_value = encoder.ok ? 1 : 0;
    thigh_tracker.update(rawReadSucceeded(thigh.ok, thigh.reason), timestamp_us);
    shank_tracker.update(rawReadSucceeded(shank.ok, shank.reason), timestamp_us);
    as5600_tracker.update(rawReadSucceeded(encoder.ok, encoder.reason), timestamp_us);
  }

  Serial.print("SAMPLE,mode=");
  Serial.print(modeName(active_mode));
  Serial.print(",sample_index=");
  Serial.print(sample_index);
  Serial.print(",timestamp_us=");
  Serial.print(timestamp_us);
  Serial.print(",interval_us=");
  Serial.print(interval_us);

  printImuFields("thigh", thigh_ok_value, thigh.reason, thigh, thigh_tracker);
  printImuFields("shank", shank_ok_value, shank.reason, shank, shank_tracker);

  Serial.print(",as5600_ok=");
  Serial.print(as5600_ok_value);
  Serial.print(",as5600_reason=");
  Serial.print(encoder.reason);
  Serial.print(",as5600_raw=");
  Serial.print(encoder.raw);
  Serial.print(",as5600_failed_reads=");
  Serial.print(as5600_tracker.failed_reads);
  Serial.print(",as5600_first_failure_us=");
  Serial.println(as5600_tracker.first_failure_us);

  ++sample_index;
}

}  // namespace

void setup() {
  pinMode(exo::PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(exo::PIN_MOTOR_ENABLE, LOW);

  Serial.begin(exo::SERIAL_BAUD_RATE);
  const uint32_t wait_start = millis();
  while (!Serial && static_cast<uint32_t>(millis() - wait_start) < exo::SERIAL_WAIT_TIMEOUT_MS) {
  }
  printBootIdentity();
  last_identity_ms = millis();
}

void loop() {
  serviceCommands();

  if (active_mode == DiagnosticMode::WAITING) {
    const uint32_t now_ms = millis();
    if (static_cast<uint32_t>(now_ms - last_identity_ms) >= BOOT_IDENTITY_PERIOD_MS) {
      printBootIdentity();
      last_identity_ms = now_ms;
    }
    return;
  }

  const uint32_t now_us = micros();
  if (static_cast<uint32_t>(now_us - last_sample_us) < SAMPLE_PERIOD_US_DIAG) {
    return;
  }
  last_sample_us += SAMPLE_PERIOD_US_DIAG;
  if (static_cast<int32_t>(now_us - last_sample_us) > static_cast<int32_t>(SAMPLE_PERIOD_US_DIAG * 4U)) {
    last_sample_us = now_us;
  }

  acquireAndPrintSample();
}
