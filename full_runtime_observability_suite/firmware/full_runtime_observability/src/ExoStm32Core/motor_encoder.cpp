#include "motor_encoder.h"

#include "config.h"

namespace exo {
namespace {

bool previous_valid = false;
float previous_angle_deg = 0.0f;
uint32_t previous_timestamp_us = 0;

float wrapAngle360(float angle_deg) {
  while (angle_deg >= 360.0f) {
    angle_deg -= 360.0f;
  }
  while (angle_deg < 0.0f) {
    angle_deg += 360.0f;
  }
  return angle_deg;
}

float rawAs5600ToAngleDeg(uint16_t raw_angle) {
  return wrapAngle360(
      (static_cast<float>(raw_angle) * 360.0f / AS5600_COUNTS_PER_REV) -
      MOTOR_ENCODER_ZERO_OFFSET_DEG);
}

float shortestAngleDeltaDeg(float current_deg, float previous_deg) {
  float delta = current_deg - previous_deg;
  while (delta > 180.0f) {
    delta -= 360.0f;
  }
  while (delta < -180.0f) {
    delta += 360.0f;
  }
  return delta;
}

float elapsedSeconds(uint32_t current_timestamp_us, uint32_t previous_timestamp_us_value) {
  return static_cast<float>(static_cast<uint32_t>(current_timestamp_us - previous_timestamp_us_value)) /
         1000000.0f;
}

bool isValidSpeedDt(float dt_s) {
  return dt_s >= MIN_VALID_DT_S && dt_s <= MAX_VALID_DT_S;
}

float estimateSpeedDegPerSecond(float current_angle_deg, float previous_angle_deg_value, float dt_s) {
  return shortestAngleDeltaDeg(current_angle_deg, previous_angle_deg_value) / dt_s;
}

void clearHistory() {
  previous_valid = false;
  previous_angle_deg = 0.0f;
  previous_timestamp_us = 0;
}

void rememberSample(float angle_deg, uint32_t timestamp_us) {
  previous_valid = true;
  previous_angle_deg = angle_deg;
  previous_timestamp_us = timestamp_us;
}

}  // namespace

void resetMotorEncoderProcessor() { clearHistory(); }

MotorEncoderOutput updateMotorEncoder(bool motor_encoder_ok,
                                      uint16_t motor_encoder_raw,
                                      uint32_t timestamp_us) {
  MotorEncoderOutput output;

  if (!motor_encoder_ok) {
    clearHistory();
    return output;
  }

  output.motor_angle_deg = rawAs5600ToAngleDeg(motor_encoder_raw);

  if (previous_valid) {
    const float dt_s = elapsedSeconds(timestamp_us, previous_timestamp_us);
    if (isValidSpeedDt(dt_s)) {
      output.motor_speed_deg_s = estimateSpeedDegPerSecond(
          output.motor_angle_deg, previous_angle_deg, dt_s);
    }
  }

  rememberSample(output.motor_angle_deg, timestamp_us);
  return output;
}

}  // namespace exo
