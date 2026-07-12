#include "as5600_encoder_service.h"

#include <math.h>

#include "config.h"

namespace exo {
namespace {

constexpr uint8_t AS5600_REG_RAW_ANGLE_HIGH = 0x0C;
constexpr uint32_t SIMPLEFOC_SNAPSHOT_STALE_US = 50000;
constexpr uint32_t ENCODER_BUS_RECOVERY_COOLDOWN_MS = 100;
constexpr uint8_t ENCODER_BUS_FAULT_THRESHOLD = SENSOR_READ_FAIL_THRESHOLD;

As5600EncoderSnapshot last_snapshot;
As5600EncoderSnapshot last_frame_result;
bool simplefoc_snapshot_active = false;

struct EncoderRuntimeHealth {
  bool ready = false;
  bool has_last_valid = false;
  uint8_t consecutive_failures = 0;
  uint8_t consecutive_successes = 0;
  uint32_t last_success_us = 0;
  const char* last_failure_reason = "not_read_yet";
};

EncoderRuntimeHealth encoder_health;

struct EncoderBusRecovery {
  bool paused = false;
  uint8_t consecutive_bus_failures = 0;
  uint32_t pause_until_ms = 0;
};

EncoderBusRecovery encoder_bus_recovery;

void resetEncoderRuntimeHealth() {
  encoder_health.ready = false;
  encoder_health.has_last_valid = false;
  encoder_health.consecutive_failures = 0;
  encoder_health.consecutive_successes = 0;
  encoder_health.last_success_us = 0;
  encoder_health.last_failure_reason = "not_read_yet";
  encoder_bus_recovery = EncoderBusRecovery();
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

void applyEncoderBusSettings() {
#if defined(ARDUINO_ARCH_RENESAS) || defined(ARDUINO_ARCH_AVR) || defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_ARCH_ESP32)
  EXO_ENCODER_I2C_BUS.setWireTimeout(WIRE1_I2C_TIMEOUT_US, true);
#endif
}

bool i2cDeviceResponds(TwoWire& bus, uint8_t address) {
  bus.beginTransmission(address);
  return bus.endTransmission() == 0;
}

void recoverEncoderBusIfNeeded(uint32_t now_ms) {
  if (!encoder_bus_recovery.paused) {
    return;
  }
  if (static_cast<int32_t>(now_ms - encoder_bus_recovery.pause_until_ms) < 0) {
    return;
  }

  EXO_ENCODER_I2C_BUS.end();
  EXO_ENCODER_I2C_BUS.begin();
  applyEncoderBusSettings();
  encoder_bus_recovery.paused = false;
  encoder_bus_recovery.consecutive_bus_failures = i2cDeviceResponds(EXO_ENCODER_I2C_BUS, I2C_ADDRESS_AS5600)
                                                      ? 0
                                                      : ENCODER_BUS_FAULT_THRESHOLD;
}

void updateEncoderBusFaultState(const As5600EncoderSnapshot& sample) {
  if (sample.ok) {
    encoder_bus_recovery.consecutive_bus_failures = 0;
    encoder_bus_recovery.paused = false;
    return;
  }
  if (!reasonEquals(sample.failure_reason, "ack_failed") &&
      !reasonEquals(sample.failure_reason, "short_read")) {
    return;
  }
  if (encoder_bus_recovery.consecutive_bus_failures < ENCODER_BUS_FAULT_THRESHOLD) {
    ++encoder_bus_recovery.consecutive_bus_failures;
  }
  if (encoder_bus_recovery.consecutive_bus_failures >= ENCODER_BUS_FAULT_THRESHOLD &&
      !encoder_bus_recovery.paused) {
    encoder_bus_recovery.paused = true;
    encoder_bus_recovery.pause_until_ms = millis() + ENCODER_BUS_RECOVERY_COOLDOWN_MS;
  }
}

uint16_t angleRadToRaw12(float angle_rad) {
  if (!isfinite(angle_rad)) {
    return 0;
  }

  float wrapped_rad = fmodf(angle_rad, TWO_PI);
  if (wrapped_rad < 0.0f) {
    wrapped_rad += TWO_PI;
  }

  int raw = static_cast<int>((wrapped_rad * AS5600_COUNTS_PER_REV / TWO_PI) + 0.5f);
  raw %= static_cast<int>(AS5600_COUNTS_PER_REV);
  if (raw < 0) {
    raw += static_cast<int>(AS5600_COUNTS_PER_REV);
  }
  return static_cast<uint16_t>(raw);
}

bool readRegisters(TwoWire& bus, uint8_t address, uint8_t start_reg, uint8_t* buffer, uint8_t length,
                   const char** failure_reason) {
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

As5600EncoderSnapshot updateEncoderReadiness(const As5600EncoderSnapshot& sample) {
  updateEncoderBusFaultState(sample);

  if (sample.ok) {
    const bool first_valid_sample = !encoder_health.has_last_valid;
    last_snapshot = sample;
    encoder_health.has_last_valid = true;
    encoder_health.last_success_us = sample.timestamp_us;
    encoder_health.last_failure_reason = "none";
    encoder_health.consecutive_failures = 0;
    if (first_valid_sample) {
      encoder_health.consecutive_successes = SENSOR_READ_RECOVER_THRESHOLD;
      encoder_health.ready = true;
    } else {
      if (encoder_health.consecutive_successes < SENSOR_READ_RECOVER_THRESHOLD) {
        ++encoder_health.consecutive_successes;
      }
      if (encoder_health.consecutive_successes >= SENSOR_READ_RECOVER_THRESHOLD) {
        encoder_health.ready = true;
      }
    }
    As5600EncoderSnapshot published = sample;
    published.ok = encoder_health.ready;
    published.failure_reason = encoder_health.ready ? "none" : "read_failed";
    return published;
  }

  if (encoder_health.consecutive_failures < SENSOR_READ_FAIL_THRESHOLD) {
    ++encoder_health.consecutive_failures;
  }
  encoder_health.consecutive_successes = 0;
  encoder_health.last_failure_reason = sample.failure_reason;

  if (encoder_health.ready && encoder_health.has_last_valid &&
      encoder_health.consecutive_failures < SENSOR_READ_FAIL_THRESHOLD) {
    As5600EncoderSnapshot held = last_snapshot;
    held.ok = true;
    held.timestamp_us = sample.timestamp_us;
    held.simplefoc_snapshot = sample.simplefoc_snapshot;
    held.failure_reason = sample.failure_reason;
    return held;
  }

  if (encoder_health.consecutive_failures >= SENSOR_READ_FAIL_THRESHOLD) {
    encoder_health.ready = false;
  }

  As5600EncoderSnapshot failed = sample;
  failed.ok = false;
  failed.failure_reason = encoder_health.last_failure_reason;
  return failed;
}

As5600EncoderSnapshot readRawAs5600(uint32_t timestamp_us) {
  As5600EncoderSnapshot snapshot;
  snapshot.timestamp_us = timestamp_us;
  snapshot.simplefoc_snapshot = false;
  snapshot.failure_reason = "read_failed";

  const uint32_t now_ms = millis();
  recoverEncoderBusIfNeeded(now_ms);
  if (encoder_bus_recovery.paused) {
    snapshot.failure_reason = "ack_failed";
    return updateEncoderReadiness(snapshot);
  }

  uint8_t data[2] = {};
  const char* failure_reason = "read_failed";
  if (readRegisters(EXO_ENCODER_I2C_BUS, I2C_ADDRESS_AS5600, AS5600_REG_RAW_ANGLE_HIGH,
                    data, sizeof(data), &failure_reason)) {
    if ((data[0] & 0xF0) != 0) {
      snapshot.failure_reason = "invalid_raw";
      return updateEncoderReadiness(snapshot);
    }
    snapshot.ok = true;
    snapshot.raw_angle = static_cast<uint16_t>(((data[0] & 0x0F) << 8) | data[1]);
    snapshot.failure_reason = "none";
  } else {
    snapshot.failure_reason = failure_reason;
  }

  return updateEncoderReadiness(snapshot);
}

bool simpleFocSnapshotFresh(uint32_t timestamp_us) {
  if (!last_snapshot.ok || !last_snapshot.simplefoc_snapshot) {
    return false;
  }
  const uint32_t age_us = static_cast<uint32_t>(timestamp_us - last_snapshot.timestamp_us);
  return age_us <= SIMPLEFOC_SNAPSHOT_STALE_US;
}

}  // namespace

void initializeAs5600EncoderService() {
  last_snapshot = As5600EncoderSnapshot();
  last_frame_result = As5600EncoderSnapshot();
  simplefoc_snapshot_active = false;
  resetEncoderRuntimeHealth();
  applyEncoderBusSettings();
}

void setAs5600SimpleFocSnapshotActive(bool active) {
  simplefoc_snapshot_active = active;
}

bool isAs5600SimpleFocSnapshotActive() {
  return simplefoc_snapshot_active;
}

void publishAs5600SimpleFocAngleRad(float angle_rad, uint32_t timestamp_us) {
  As5600EncoderSnapshot snapshot;
  snapshot.ok = isfinite(angle_rad);
  snapshot.raw_angle = angleRadToRaw12(angle_rad);
  snapshot.timestamp_us = timestamp_us;
  snapshot.simplefoc_snapshot = true;
  snapshot.failure_reason = snapshot.ok ? "none" : "invalid_raw";
  (void)updateEncoderReadiness(snapshot);
}

As5600EncoderSnapshot readAs5600EncoderForFrame(uint32_t timestamp_us) {
  // When SimpleFOC is actively controlling the motor, do not perform an extra raw Wire read.
  // The 100 Hz frame consumes the latest fast-loop snapshot instead. This avoids two active
  // AS5600 readers on the same I2C bus during motor operation.
  if (simplefoc_snapshot_active) {
    if (simpleFocSnapshotFresh(timestamp_us)) {
      last_frame_result = last_snapshot;
      return last_frame_result;
    }

    As5600EncoderSnapshot stale;
    stale.timestamp_us = timestamp_us;
    stale.simplefoc_snapshot = true;
    stale.failure_reason = "read_failed";
    last_frame_result = updateEncoderReadiness(stale);
    return last_frame_result;
  }

  // With the motor disabled/not-ready, SimpleFOC is not reading the encoder. A single raw
  // acquisition read remains safe and keeps telemetry/diagnostics available before enable.
  last_frame_result = readRawAs5600(timestamp_us);
  return last_frame_result;
}

As5600EncoderSnapshot getLastAs5600EncoderSnapshot() {
  return last_snapshot;
}

As5600EncoderSnapshot getLastAs5600FrameResult() {
  return last_frame_result;
}

}  // namespace exo
