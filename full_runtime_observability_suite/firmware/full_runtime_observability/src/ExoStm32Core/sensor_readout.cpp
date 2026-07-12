#include "sensor_readout.h"

#include "as5600_encoder_service.h"
#include "config.h"
#include "full_runtime_observability.h"

#if defined(__has_include)
#if __has_include(<Arduino_Modulino.h>)
#include <Arduino_Modulino.h>
#define EXO_HAS_ARDUINO_MODULINO 1
#endif
#endif

#ifndef EXO_HAS_ARDUINO_MODULINO
#define EXO_HAS_ARDUINO_MODULINO 0
#endif

namespace exo {
namespace {

constexpr uint8_t LSM6DSOX_REG_WHO_AM_I = 0x0F;
constexpr uint8_t LSM6DSOX_WHO_AM_I_VALUE = 0x6C;
constexpr uint8_t LSM6DSOX_REG_CTRL1_XL = 0x10;
constexpr uint8_t LSM6DSOX_REG_CTRL2_G = 0x11;
constexpr uint8_t LSM6DSOX_REG_CTRL3_C = 0x12;
constexpr uint8_t LSM6DSOX_REG_OUTX_L_G = 0x22;
constexpr uint32_t WIRE1_BUS_RECOVERY_INITIAL_COOLDOWN_MS = IMU_RUNTIME_RECHECK_COOLDOWN_MS;
constexpr uint32_t WIRE1_BUS_RECOVERY_MAX_COOLDOWN_MS = 2000;
constexpr uint8_t WIRE1_BUS_FAULT_THRESHOLD = SENSOR_READ_FAIL_THRESHOLD;


constexpr float LSM6DSOX_ACCEL_2G_SCALE_G_PER_LSB = 0.000061f;
constexpr float LSM6DSOX_GYRO_250DPS_SCALE_DPS_PER_LSB = 0.00875f;

struct AnalogRawReadings {
  int emg_1_raw_adc = 0;
  int emg_2_raw_adc = 0;
  int heel_force_raw_adc = 0;
  int cable_force_raw_adc = 0;
};

struct ImuProbeResult {
  bool ack = false;
  uint8_t who_am_i = 0;
  bool chip_valid = false;
  bool configured = false;
  const char* failure_reason = "not_configured";
};

struct SensorDiscoverySnapshot {
  bool thigh_imu_configured = false;
  bool shank_imu_configured = false;

  ImuProbeResult thigh_imu;
  ImuProbeResult shank_imu;

  bool as5600_ack = false;
  bool as5600_read_ok = false;
  uint16_t as5600_raw_angle = 0;
  const char* as5600_failure_reason = "not_read_yet";
};

SensorDiscoverySnapshot g_sensor_discovery;
uint32_t g_last_imu_recheck_ms = 0;
bool g_force_imu_recheck_after_boot = false;

struct Wire1BusRecovery {
  bool paused = false;
  uint8_t consecutive_joint_failures = 0;
  uint32_t pause_until_ms = 0;
  uint32_t retry_cooldown_ms = WIRE1_BUS_RECOVERY_INITIAL_COOLDOWN_MS;
};

Wire1BusRecovery g_wire1_bus_recovery;

struct ImuRuntimeHealth {
  bool configured = false;
  bool ready = false;
  bool has_last_valid = false;
  uint8_t consecutive_failures = 0;
  uint8_t consecutive_successes = 0;
  uint32_t last_success_us = 0;
  const char* last_failure_reason = "not_configured";
  ImuMeasurement last_valid;
};

ImuRuntimeHealth g_thigh_imu_health;
ImuRuntimeHealth g_shank_imu_health;

void applyWire1BusSettings();
void restartWire1ImuBus();
bool reasonEquals(const char* actual, const char* expected);

void resetImuRuntimeHealth(ImuRuntimeHealth& health, bool configured,
                           const char* failure_reason = "not_configured") {
  health.configured = configured;
  health.ready = configured;
  health.has_last_valid = false;
  health.consecutive_failures = 0;
  health.consecutive_successes = configured ? SENSOR_READ_RECOVER_THRESHOLD : 0;
  health.last_success_us = 0;
  health.last_failure_reason = configured ? "none" : failure_reason;
  health.last_valid = ImuMeasurement();
}

void applyImuConfigurationState(ImuRuntimeHealth& health, const ImuProbeResult& probe) {
  if (!probe.configured) {
    health.configured = false;
    health.ready = false;
    health.consecutive_failures = SENSOR_READ_FAIL_THRESHOLD;
    health.consecutive_successes = 0;
    health.last_failure_reason = probe.failure_reason;
    return;
  }
  if (!health.configured) {
    resetImuRuntimeHealth(health, true);
    return;
  }
  health.configured = true;
}

void initializeAnalogInputPins() {
  pinMode(PIN_EMG_1, INPUT);
  pinMode(PIN_EMG_2, INPUT);
  pinMode(PIN_HEEL_FSR, INPUT);
  pinMode(PIN_CABLE_TENSION_FSR, INPUT);
}

void initializeSensorBuses() {
  // Modulino Movement IMUs live on the UNO R4 WiFi Qwiic bus (Wire1).
#if EXO_HAS_ARDUINO_MODULINO
  Modulino.begin();
#endif

  restartWire1ImuBus();
  EXO_ENCODER_I2C_BUS.begin();
  initializeAs5600EncoderService();
}

void applyWire1BusSettings() {
#if defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_AVR) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32)
  EXO_IMU_I2C_BUS.setWireTimeout(WIRE1_I2C_TIMEOUT_US, true);
#endif
}

void restartWire1ImuBus() {
  obsNoteWire1Restart();
  EXO_IMU_I2C_BUS.end();
  EXO_IMU_I2C_BUS.begin();
  applyWire1BusSettings();
}

bool writeRegister(TwoWire& bus, uint8_t address, uint8_t reg, uint8_t value) {
  bus.beginTransmission(address);
  bus.write(reg);
  bus.write(value);
  return bus.endTransmission() == 0;
}

bool readRegisters(TwoWire& bus, uint8_t address, uint8_t start_reg, uint8_t* buffer, uint8_t length,
                   const char** failure_reason = nullptr) {
  bus.beginTransmission(address);
  bus.write(start_reg);
  if (bus.endTransmission(false) != 0) {
    if (failure_reason != nullptr) {
      *failure_reason = "ack_failed";
    }
    return false;
  }

  const uint8_t received = bus.requestFrom(address, length);
  if (received != length) {
    if (failure_reason != nullptr) {
      *failure_reason = "short_read";
    }
    return false;
  }

  for (uint8_t i = 0; i < length; ++i) {
    buffer[i] = bus.read();
  }

  if (failure_reason != nullptr) {
    *failure_reason = "none";
  }
  return true;
}

bool i2cDeviceResponds(TwoWire& bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

ImuProbeResult probeLsm6dsox(TwoWire& bus, uint8_t address) {
  ImuProbeResult result;
  result.ack = i2cDeviceResponds(bus, address);
  if (!result.ack) {
    result.failure_reason = "ack_failed";
    return result;
  }

  const char* failure_reason = "who_failed";
  result.chip_valid = readRegisters(bus, address, LSM6DSOX_REG_WHO_AM_I, &result.who_am_i, 1, &failure_reason)
                      && result.who_am_i == LSM6DSOX_WHO_AM_I_VALUE;
  result.failure_reason = result.chip_valid ? "none" : "who_failed";
  return result;
}

bool configureLsm6dsox(TwoWire& bus, uint8_t address) {
  bool ok = true;

  // CTRL3_C: block data update + register auto-increment.
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL3_C, 0x44) && ok;

  // CTRL1_XL: accelerometer 104 Hz, +/- 2 g.
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL1_XL, 0x40) && ok;

  // CTRL2_G: gyroscope 104 Hz, 250 dps.
  ok = writeRegister(bus, address, LSM6DSOX_REG_CTRL2_G, 0x40) && ok;

  return ok;
}

int16_t readInt16LittleEndian(const uint8_t low_byte, const uint8_t high_byte) {
  return static_cast<int16_t>((static_cast<uint16_t>(high_byte) << 8) | low_byte);
}

ImuMeasurement readLsm6dsoxMeasurement(TwoWire& bus, uint8_t address, bool configured) {
  ImuMeasurement measurement;
  if (!configured) {
    measurement.failure_reason = "not_configured";
    return measurement;
  }

  uint8_t data[12] = {};
  const char* failure_reason = "read_failed";
  measurement.ok = readRegisters(bus, address, LSM6DSOX_REG_OUTX_L_G, data, sizeof(data), &failure_reason);
  if (!measurement.ok) {
    measurement.failure_reason = failure_reason;
    return measurement;
  }
  measurement.failure_reason = "none";

  measurement.gx_raw = readInt16LittleEndian(data[0], data[1]);
  measurement.gy_raw = readInt16LittleEndian(data[2], data[3]);
  measurement.gz_raw = readInt16LittleEndian(data[4], data[5]);

  measurement.ax_raw = readInt16LittleEndian(data[6], data[7]);
  measurement.ay_raw = readInt16LittleEndian(data[8], data[9]);
  measurement.az_raw = readInt16LittleEndian(data[10], data[11]);

  measurement.ax_g = measurement.ax_raw * LSM6DSOX_ACCEL_2G_SCALE_G_PER_LSB;
  measurement.ay_g = measurement.ay_raw * LSM6DSOX_ACCEL_2G_SCALE_G_PER_LSB;
  measurement.az_g = measurement.az_raw * LSM6DSOX_ACCEL_2G_SCALE_G_PER_LSB;

  measurement.gx_dps = measurement.gx_raw * LSM6DSOX_GYRO_250DPS_SCALE_DPS_PER_LSB;
  measurement.gy_dps = measurement.gy_raw * LSM6DSOX_GYRO_250DPS_SCALE_DPS_PER_LSB;
  measurement.gz_dps = measurement.gz_raw * LSM6DSOX_GYRO_250DPS_SCALE_DPS_PER_LSB;

  return measurement;
}

AnalogRawReadings readAnalogRawInputs() {
  AnalogRawReadings readings;
  readings.emg_1_raw_adc = analogRead(PIN_EMG_1);
  readings.emg_2_raw_adc = analogRead(PIN_EMG_2);
  readings.heel_force_raw_adc = analogRead(PIN_HEEL_FSR);
  readings.cable_force_raw_adc = analogRead(PIN_CABLE_TENSION_FSR);
  return readings;
}

SensorDiscoverySnapshot scanImuDiscoveryOnce() {
  SensorDiscoverySnapshot snapshot;

  snapshot.thigh_imu = probeLsm6dsox(EXO_IMU_I2C_BUS, I2C_ADDRESS_THIGH_IMU);
  snapshot.shank_imu = probeLsm6dsox(EXO_IMU_I2C_BUS, I2C_ADDRESS_SHANK_IMU);

  if (snapshot.thigh_imu.chip_valid) {
    snapshot.thigh_imu.configured = configureLsm6dsox(EXO_IMU_I2C_BUS, I2C_ADDRESS_THIGH_IMU);
    if (!snapshot.thigh_imu.configured) {
      snapshot.thigh_imu.failure_reason = "config_failed";
    }
  }
  if (snapshot.shank_imu.chip_valid) {
    snapshot.shank_imu.configured = configureLsm6dsox(EXO_IMU_I2C_BUS, I2C_ADDRESS_SHANK_IMU);
    if (!snapshot.shank_imu.configured) {
      snapshot.shank_imu.failure_reason = "config_failed";
    }
  }
  snapshot.thigh_imu_configured = snapshot.thigh_imu.configured;
  snapshot.shank_imu_configured = snapshot.shank_imu.configured;

  return snapshot;
}

SensorDiscoverySnapshot scanExpectedSensorMapOnce() {
  SensorDiscoverySnapshot snapshot = scanImuDiscoveryOnce();

  if (isAs5600SimpleFocSnapshotActive()) {
    const As5600EncoderSnapshot encoder = readAs5600EncoderForFrame(micros());
    snapshot.as5600_ack = encoder.ok;
    snapshot.as5600_read_ok = encoder.ok;
    snapshot.as5600_raw_angle = encoder.raw_angle;
    snapshot.as5600_failure_reason = encoder.failure_reason;
  } else {
    snapshot.as5600_ack = i2cDeviceResponds(EXO_ENCODER_I2C_BUS, I2C_ADDRESS_AS5600);
    const As5600EncoderSnapshot encoder = readAs5600EncoderForFrame(micros());
    snapshot.as5600_read_ok = encoder.ok;
    snapshot.as5600_raw_angle = encoder.raw_angle;
    snapshot.as5600_failure_reason = encoder.failure_reason;
  }

  return snapshot;
}

bool imusConfigured(const SensorDiscoverySnapshot& snapshot) {
  return snapshot.thigh_imu_configured && snapshot.shank_imu_configured;
}

bool runtimeImusReady() {
  return g_thigh_imu_health.ready && g_shank_imu_health.ready;
}

bool runtimeWire1DualImuRecoveryNeeded() {
  const bool both_not_ready = !g_thigh_imu_health.ready && !g_shank_imu_health.ready;
  const bool both_not_configured = !g_thigh_imu_health.configured && !g_shank_imu_health.configured;
  const bool both_failing_reads =
      g_thigh_imu_health.consecutive_failures >= SENSOR_READ_FAIL_THRESHOLD &&
      g_shank_imu_health.consecutive_failures >= SENSOR_READ_FAIL_THRESHOLD;
  return both_not_configured || (both_not_ready && both_failing_reads);
}

SensorDiscoverySnapshot scanExpectedSensorMapWithBootRetry() {
  SensorDiscoverySnapshot snapshot;
  const uint32_t start_ms = millis();
  uint8_t attempts = 0;

  do {
    if (attempts > 0) {
      restartWire1ImuBus();
    }
    snapshot = scanExpectedSensorMapOnce();
    ++attempts;
    if (imusConfigured(snapshot)) {
      break;
    }
    if (attempts >= IMU_BOOT_RETRY_MAX_ATTEMPTS) {
      break;
    }
    delay(IMU_BOOT_RETRY_DELAY_MS);
  } while (static_cast<uint32_t>(millis() - start_ms) < IMU_BOOT_RETRY_WINDOW_MS);

  return snapshot;
}

void recheckImuDiscoveryIfNeeded(bool force) {
  if (!force && imusConfigured(g_sensor_discovery) && runtimeImusReady()) {
    g_force_imu_recheck_after_boot = false;
    return;
  }

  const uint32_t now_ms = millis();
  const bool force_after_boot = g_force_imu_recheck_after_boot;
  if (!force && !force_after_boot &&
      static_cast<uint32_t>(now_ms - g_last_imu_recheck_ms) < IMU_RUNTIME_RECHECK_COOLDOWN_MS) {
    return;
  }

  // Recovery exclusively owns Wire1 restart.  Discovery only probes/configures
  // when the bus is available, and never touches the independent AS5600 bus.
  if (g_wire1_bus_recovery.paused) {
    return;
  }
  obsNoteWire1Recheck();
  const SensorDiscoverySnapshot current = scanImuDiscoveryOnce();
  g_sensor_discovery.thigh_imu = current.thigh_imu;
  g_sensor_discovery.shank_imu = current.shank_imu;
  g_sensor_discovery.thigh_imu_configured = current.thigh_imu_configured;
  g_sensor_discovery.shank_imu_configured = current.shank_imu_configured;
  applyImuConfigurationState(g_thigh_imu_health, current.thigh_imu);
  applyImuConfigurationState(g_shank_imu_health, current.shank_imu);
  g_force_imu_recheck_after_boot = false;
  g_last_imu_recheck_ms = now_ms;
}

ImuMeasurement updateImuReadiness(ImuRuntimeHealth& health, const ImuMeasurement& sample, uint32_t timestamp_us) {
  if (!health.configured) {
    health.ready = false;
    health.consecutive_failures = SENSOR_READ_FAIL_THRESHOLD;
    health.consecutive_successes = 0;
    ImuMeasurement failed;
    failed.failure_reason = health.last_failure_reason;
    return failed;
  }

  if (sample.ok) {
    const bool first_valid_sample = !health.has_last_valid;
    health.last_valid = sample;
    health.has_last_valid = true;
    health.last_success_us = timestamp_us;
    health.last_failure_reason = "none";
    health.consecutive_failures = 0;
    if (first_valid_sample) {
      health.consecutive_successes = SENSOR_READ_RECOVER_THRESHOLD;
      health.ready = true;
    } else {
      if (health.consecutive_successes < SENSOR_READ_RECOVER_THRESHOLD) {
        ++health.consecutive_successes;
      }
      if (health.consecutive_successes >= SENSOR_READ_RECOVER_THRESHOLD) {
        health.ready = true;
      }
    }
    ImuMeasurement published = sample;
    published.ok = health.ready;
    published.failure_reason = health.ready ? "none" : "read_failed";
    return published;
  }

  if (health.consecutive_failures < SENSOR_READ_FAIL_THRESHOLD) {
    ++health.consecutive_failures;
  }
  health.consecutive_successes = 0;
  health.last_failure_reason = sample.failure_reason;

  if (health.ready && health.has_last_valid && health.consecutive_failures < SENSOR_READ_FAIL_THRESHOLD) {
    ImuMeasurement held = health.last_valid;
    held.ok = true;
    held.failure_reason = sample.failure_reason;
    return held;
  }

  if (health.consecutive_failures >= SENSOR_READ_FAIL_THRESHOLD) {
    health.ready = false;
  }
  ImuMeasurement failed;
  failed.failure_reason = health.last_failure_reason;
  return failed;
}

SensorMeasurements assembleSensorMeasurements(uint32_t sample_index,
                                               uint32_t timestamp_us,
                                               const AnalogRawReadings& analog,
                                               const ImuMeasurement& thigh,
                                               const ImuMeasurement& shank,
                                               const As5600EncoderSnapshot& encoder) {
  SensorMeasurements measurements;

  measurements.sample_index = sample_index;
  measurements.timestamp_us = timestamp_us;
  measurements.emg_1_raw_adc = analog.emg_1_raw_adc;
  measurements.emg_2_raw_adc = analog.emg_2_raw_adc;
  measurements.heel_force_raw_adc = analog.heel_force_raw_adc;
  measurements.cable_force_raw_adc = analog.cable_force_raw_adc;
  measurements.thigh_imu = thigh;
  measurements.shank_imu = shank;
  measurements.motor_encoder_ok = encoder.ok;
  measurements.motor_encoder_raw = encoder.raw_angle;

  return measurements;
}

void printAddressOrNa(Stream& output, bool ok, uint8_t address) {
  if (!ok) {
    output.print("NA");
    return;
  }
  output.print("0x");
  if (address < 16) {
    output.print('0');
  }
  output.print(address, HEX);
}

void printByteHexOrNa(Stream& output, bool ok, uint8_t value) {
  if (!ok) {
    output.print("NA");
    return;
  }
  output.print("0x");
  if (value < 16) {
    output.print('0');
  }
  output.print(value, HEX);
}

bool reasonEquals(const char* actual, const char* expected) {
  if (actual == nullptr || expected == nullptr) {
    return false;
  }
  while (*actual != '\0' && *expected != '\0') {
    if (*actual != *expected) {
      return false;
    }
    ++actual;
    ++expected;
  }
  return *actual == *expected;
}

bool isRecoverableI2cFailure(const ImuMeasurement& measurement) {
  return !measurement.ok &&
         (reasonEquals(measurement.failure_reason, "ack_failed") ||
          reasonEquals(measurement.failure_reason, "short_read"));
}

void scheduleWire1BusRecovery(uint32_t now_ms) {
  if (g_wire1_bus_recovery.paused) {
    return;
  }

  obsNoteWire1RecoveryScheduled();
  g_wire1_bus_recovery.paused = true;
  g_wire1_bus_recovery.consecutive_joint_failures = WIRE1_BUS_FAULT_THRESHOLD;
  g_wire1_bus_recovery.pause_until_ms = now_ms + g_wire1_bus_recovery.retry_cooldown_ms;
}

void scheduleWire1BusRetry(uint32_t now_ms) {
  const uint32_t cooldown_ms = g_wire1_bus_recovery.retry_cooldown_ms;
  g_wire1_bus_recovery.paused = true;
  g_wire1_bus_recovery.consecutive_joint_failures = WIRE1_BUS_FAULT_THRESHOLD;
  g_wire1_bus_recovery.pause_until_ms = now_ms + cooldown_ms;
  g_wire1_bus_recovery.retry_cooldown_ms =
      cooldown_ms < (WIRE1_BUS_RECOVERY_MAX_COOLDOWN_MS / 2)
          ? cooldown_ms * 2
          : WIRE1_BUS_RECOVERY_MAX_COOLDOWN_MS;
}

bool recoverWire1BusIfNeeded(uint32_t now_ms) {
  if (!g_wire1_bus_recovery.paused) {
    return false;
  }
  if (static_cast<int32_t>(now_ms - g_wire1_bus_recovery.pause_until_ms) < 0) {
    return false;
  }

  // One due recovery attempt owns exactly one restart, discovery probe, and
  // configuration pass.  Discovery is skipped for this frame afterwards.
  restartWire1ImuBus();

  const SensorDiscoverySnapshot current = scanImuDiscoveryOnce();
  g_sensor_discovery.thigh_imu = current.thigh_imu;
  g_sensor_discovery.shank_imu = current.shank_imu;
  g_sensor_discovery.thigh_imu_configured = current.thigh_imu_configured;
  g_sensor_discovery.shank_imu_configured = current.shank_imu_configured;
  applyImuConfigurationState(g_thigh_imu_health, current.thigh_imu);
  applyImuConfigurationState(g_shank_imu_health, current.shank_imu);
  g_last_imu_recheck_ms = now_ms;

  const bool both_unavailable =
      !current.thigh_imu_configured && !current.shank_imu_configured;
  obsNoteWire1RecoveryAttempt(!both_unavailable);
  if (both_unavailable) {
    scheduleWire1BusRetry(now_ms);
  } else {
    g_wire1_bus_recovery = Wire1BusRecovery();
  }
  return true;
}

void updateWire1BusFaultState(const ImuMeasurement& thigh_raw,
                              const ImuMeasurement& shank_raw,
                              uint32_t now_ms) {
  if (runtimeWire1DualImuRecoveryNeeded() &&
      !g_wire1_bus_recovery.paused) {
    scheduleWire1BusRecovery(now_ms);
  }

  if (thigh_raw.ok || shank_raw.ok) {
    g_wire1_bus_recovery = Wire1BusRecovery();
    return;
  }

  if (!isRecoverableI2cFailure(thigh_raw) || !isRecoverableI2cFailure(shank_raw)) {
    return;
  }

  if (g_wire1_bus_recovery.consecutive_joint_failures < WIRE1_BUS_FAULT_THRESHOLD) {
    ++g_wire1_bus_recovery.consecutive_joint_failures;
  }
  if (g_wire1_bus_recovery.consecutive_joint_failures >= WIRE1_BUS_FAULT_THRESHOLD &&
      !g_wire1_bus_recovery.paused) {
    scheduleWire1BusRecovery(now_ms);
  }
}

}  // namespace

void initializeSensorReadout() {
  initializeAnalogInputPins();
  initializeSensorBuses();
  refreshSensorDiscovery();
}

void refreshSensorDiscovery() {
  g_wire1_bus_recovery = Wire1BusRecovery();
  g_sensor_discovery = scanExpectedSensorMapWithBootRetry();
  resetImuRuntimeHealth(
      g_thigh_imu_health,
      g_sensor_discovery.thigh_imu_configured,
      g_sensor_discovery.thigh_imu.failure_reason);
  resetImuRuntimeHealth(
      g_shank_imu_health,
      g_sensor_discovery.shank_imu_configured,
      g_sensor_discovery.shank_imu.failure_reason);
  g_force_imu_recheck_after_boot = !imusConfigured(g_sensor_discovery);
  g_last_imu_recheck_ms = millis();
}

void printSensorDiscovery(Stream& output) {
  output.print("ACK,SENSOR_SCAN,bus=Wire1,imu_bus=Wire1,encoder_bus=Wire,thigh_imu=");
  output.print(g_sensor_discovery.thigh_imu_configured ? 1 : 0);
  output.print(",thigh_addr=");
  printAddressOrNa(output, true, I2C_ADDRESS_THIGH_IMU);
  output.print(",shank_imu=");
  output.print(g_sensor_discovery.shank_imu_configured ? 1 : 0);
  output.print(",shank_addr=");
  printAddressOrNa(output, true, I2C_ADDRESS_SHANK_IMU);
  output.print(",as5600=");
  output.print((g_sensor_discovery.as5600_ack && g_sensor_discovery.as5600_read_ok) ? 1 : 0);
  output.print(",as5600_addr=");
  printAddressOrNa(output, true, I2C_ADDRESS_AS5600);
  output.print(",ack_0x6A=");
  output.print(g_sensor_discovery.thigh_imu.ack ? 1 : 0);
  output.print(",who_0x6A=");
  printByteHexOrNa(output, g_sensor_discovery.thigh_imu.ack, g_sensor_discovery.thigh_imu.who_am_i);
  output.print(",seen_0x6A=");
  output.print(g_sensor_discovery.thigh_imu_configured ? 1 : 0);
  output.print(",thigh_reason=");
  output.print(g_sensor_discovery.thigh_imu.failure_reason);
  output.print(",ack_0x6B=");
  output.print(g_sensor_discovery.shank_imu.ack ? 1 : 0);
  output.print(",who_0x6B=");
  printByteHexOrNa(output, g_sensor_discovery.shank_imu.ack, g_sensor_discovery.shank_imu.who_am_i);
  output.print(",seen_0x6B=");
  output.print(g_sensor_discovery.shank_imu_configured ? 1 : 0);
  output.print(",shank_reason=");
  output.print(g_sensor_discovery.shank_imu.failure_reason);
  output.print(",ack_0x36=");
  output.print(g_sensor_discovery.as5600_ack ? 1 : 0);
  output.print(",as5600_read=");
  output.print(g_sensor_discovery.as5600_read_ok ? 1 : 0);
  output.print(",as5600_reason=");
  output.print(g_sensor_discovery.as5600_failure_reason);
  output.print(",as5600_raw=");
  output.println(g_sensor_discovery.as5600_raw_angle);
}

SensorMeasurements readSensors(uint32_t sample_index) {
  const uint32_t timestamp_us = micros();
  const uint32_t now_ms = millis();
  const bool wire1_recovery_attempted = recoverWire1BusIfNeeded(now_ms);
  if (!wire1_recovery_attempted) {
    recheckImuDiscoveryIfNeeded(false);
  }

  const AnalogRawReadings analog = readAnalogRawInputs();
  ImuMeasurement thigh_raw;
  ImuMeasurement shank_raw;
  if (g_wire1_bus_recovery.paused) {
    thigh_raw.failure_reason = "ack_failed";
    shank_raw.failure_reason = "ack_failed";
  } else {
    thigh_raw = readLsm6dsoxMeasurement(
        EXO_IMU_I2C_BUS, I2C_ADDRESS_THIGH_IMU, g_thigh_imu_health.configured);
    shank_raw = readLsm6dsoxMeasurement(
        EXO_IMU_I2C_BUS, I2C_ADDRESS_SHANK_IMU, g_shank_imu_health.configured);
  }
  updateWire1BusFaultState(thigh_raw, shank_raw, now_ms);
  const ImuMeasurement thigh = updateImuReadiness(g_thigh_imu_health, thigh_raw, timestamp_us);
  const ImuMeasurement shank = updateImuReadiness(g_shank_imu_health, shank_raw, timestamp_us);
  if (g_thigh_imu_health.configured) {
    g_sensor_discovery.thigh_imu.failure_reason = thigh.failure_reason;
  }
  if (g_shank_imu_health.configured) {
    g_sensor_discovery.shank_imu.failure_reason = shank.failure_reason;
  }

  const As5600EncoderSnapshot encoder = readAs5600EncoderForFrame(timestamp_us);
  g_sensor_discovery.as5600_ack = !reasonEquals(encoder.failure_reason, "ack_failed");
  g_sensor_discovery.as5600_read_ok = encoder.ok;
  g_sensor_discovery.as5600_raw_angle = encoder.raw_angle;
  g_sensor_discovery.as5600_failure_reason = encoder.failure_reason;

  return assembleSensorMeasurements(sample_index, timestamp_us, analog, thigh, shank, encoder);
}

}  // namespace exo
