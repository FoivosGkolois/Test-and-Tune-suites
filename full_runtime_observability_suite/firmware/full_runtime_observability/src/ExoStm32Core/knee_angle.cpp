#include "knee_angle.h"

#include <math.h>

#include "config.h"

namespace exo {
namespace {

bool filter_initialized = false;
float thigh_angle_deg = 0.0f;
float shank_angle_deg = 0.0f;
uint32_t previous_timestamp_us = 0;

float radiansToDegrees(float radians) {
  return radians * 57.2957795f;
}

float accelerationNormG(const ImuMeasurement& imu) {
  return sqrtf(imu.ax_g * imu.ax_g + imu.ay_g * imu.ay_g + imu.az_g * imu.az_g);
}

float shortestAngleErrorDeg(float target_deg, float reference_deg) {
  float error_deg = target_deg - reference_deg;
  while (error_deg > 180.0f) {
    error_deg -= 360.0f;
  }
  while (error_deg < -180.0f) {
    error_deg += 360.0f;
  }
  return error_deg;
}

float unwrapNearReferenceDeg(float new_angle_deg, float reference_angle_deg) {
  return reference_angle_deg + shortestAngleErrorDeg(new_angle_deg, reference_angle_deg);
}

float gyroRateForRotationAxisDegS(const ImuMeasurement& imu, const RuntimeParameters& parameters) {
  if (parameters.knee_imu_rotation_axis == 0) {
    return parameters.knee_imu_gyro_rate_sign * imu.gx_dps;
  }
  if (parameters.knee_imu_rotation_axis == 2) {
    return parameters.knee_imu_gyro_rate_sign * imu.gz_dps;
  }
  return parameters.knee_imu_gyro_rate_sign * imu.gy_dps;
}

float applyGyroDeadband(float gyro_rate_deg_s, float deadband_deg_s) {
  return fabsf(gyro_rate_deg_s) < deadband_deg_s ? 0.0f : gyro_rate_deg_s;
}

float adaptiveAlphaFromAccelerationNorm(float acceleration_norm_g,
                                        const RuntimeParameters& parameters) {
  float full_trust_g = parameters.knee_imu_acc_full_trust_deviation_g;
  float no_trust_g = parameters.knee_imu_acc_no_trust_deviation_g;
  const float alpha_stable = parameters.knee_imu_filter_alpha_stable;
  const float alpha_dynamic = parameters.knee_imu_filter_alpha_dynamic;

  if (no_trust_g <= full_trust_g) {
    no_trust_g = full_trust_g + 0.001f;
  }

  const float deviation_g = fabsf(acceleration_norm_g - 1.0f);
  if (deviation_g <= full_trust_g) {
    return alpha_stable;
  }
  if (deviation_g >= no_trust_g) {
    return alpha_dynamic;
  }

  const float ratio = (deviation_g - full_trust_g) / (no_trust_g - full_trust_g);
  return alpha_stable + ratio * (alpha_dynamic - alpha_stable);
}

float limitedAccelerometerCorrectionDeg(float correction_deg, float limit_deg) {
  if (correction_deg > limit_deg) {
    return limit_deg;
  }
  if (correction_deg < -limit_deg) {
    return -limit_deg;
  }
  return correction_deg;
}

float adaptiveComplementaryFilterDeg(float previous_angle_deg,
                                     float acceleration_angle_deg,
                                     float gyro_rate_deg_s,
                                     float acceleration_norm_g,
                                     float dt_s,
                                     const RuntimeParameters& parameters) {
  const float gyro_prediction_deg = previous_angle_deg + gyro_rate_deg_s * dt_s;
  const float accel_unwrapped_deg = unwrapNearReferenceDeg(acceleration_angle_deg,
                                                           gyro_prediction_deg);
  const float alpha = adaptiveAlphaFromAccelerationNorm(acceleration_norm_g, parameters);
  float accel_correction_deg = shortestAngleErrorDeg(accel_unwrapped_deg, gyro_prediction_deg);
  accel_correction_deg = limitedAccelerometerCorrectionDeg(
      accel_correction_deg,
      parameters.knee_imu_max_accel_correction_deg);
  return gyro_prediction_deg + (1.0f - alpha) * accel_correction_deg;
}

float validDeltaTimeS(uint32_t timestamp_us) {
  if (previous_timestamp_us == 0) {
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }
  const float dt_s = static_cast<float>(static_cast<uint32_t>(timestamp_us - previous_timestamp_us)) /
                     1000000.0f;
  if (dt_s < MIN_VALID_DT_S || dt_s > MAX_VALID_DT_S) {
    return static_cast<float>(SAMPLE_PERIOD_US) / 1000000.0f;
  }
  return dt_s;
}

}  // namespace

void resetKneeAngleProcessor() {
  filter_initialized = false;
  thigh_angle_deg = 0.0f;
  shank_angle_deg = 0.0f;
  previous_timestamp_us = 0;
}

float accelerationAngleDeg(const ImuMeasurement& imu, const RuntimeParameters& parameters) {
  float axis_1 = 0.0f;
  float axis_2 = 0.0f;

  if (parameters.knee_imu_rotation_axis == 0) {
    axis_1 = parameters.knee_imu_acc_axis_1_sign * imu.ay_g;
    axis_2 = parameters.knee_imu_acc_axis_2_sign * imu.az_g;
  } else if (parameters.knee_imu_rotation_axis == 2) {
    axis_1 = parameters.knee_imu_acc_axis_1_sign * imu.ay_g;
    axis_2 = parameters.knee_imu_acc_axis_2_sign * imu.ax_g;
  } else {
    // Working 2-IMU reference setup: rotation around IMU Y axis.
    axis_1 = parameters.knee_imu_acc_axis_1_sign * imu.az_g;
    axis_2 = parameters.knee_imu_acc_axis_2_sign * imu.ax_g;
  }

  return radiansToDegrees(atan2f(axis_1, axis_2));
}

KneeAngleEstimate estimateCalibratedKneeAngle(const SensorMeasurements& sensors,
                                              const RuntimeParameters& parameters) {
  KneeAngleEstimate estimate;
  estimate.valid = sensors.thigh_imu.ok && sensors.shank_imu.ok;
  if (!estimate.valid) {
    resetKneeAngleProcessor();
    return estimate;
  }

  const float thigh_acc_angle_deg = accelerationAngleDeg(sensors.thigh_imu, parameters);
  const float shank_acc_angle_deg = accelerationAngleDeg(sensors.shank_imu, parameters);

  float thigh_gyro_rate_deg_s = gyroRateForRotationAxisDegS(sensors.thigh_imu, parameters) -
                                parameters.knee_imu_thigh_gyro_bias_deg_s;
  float shank_gyro_rate_deg_s = gyroRateForRotationAxisDegS(sensors.shank_imu, parameters) -
                                parameters.knee_imu_shank_gyro_bias_deg_s;

  thigh_gyro_rate_deg_s = applyGyroDeadband(thigh_gyro_rate_deg_s,
                                            parameters.knee_imu_gyro_deadband_deg_s);
  shank_gyro_rate_deg_s = applyGyroDeadband(shank_gyro_rate_deg_s,
                                            parameters.knee_imu_gyro_deadband_deg_s);

  const float thigh_acc_norm_g = accelerationNormG(sensors.thigh_imu);
  const float shank_acc_norm_g = accelerationNormG(sensors.shank_imu);
  const float dt_s = validDeltaTimeS(sensors.timestamp_us);

  if (!filter_initialized) {
    thigh_angle_deg = thigh_acc_angle_deg;
    shank_angle_deg = shank_acc_angle_deg;
    filter_initialized = true;
  } else {
    thigh_angle_deg = adaptiveComplementaryFilterDeg(thigh_angle_deg,
                                                     thigh_acc_angle_deg,
                                                     thigh_gyro_rate_deg_s,
                                                     thigh_acc_norm_g,
                                                     dt_s,
                                                     parameters);
    shank_angle_deg = adaptiveComplementaryFilterDeg(shank_angle_deg,
                                                     shank_acc_angle_deg,
                                                     shank_gyro_rate_deg_s,
                                                     shank_acc_norm_g,
                                                     dt_s,
                                                     parameters);
  }

  previous_timestamp_us = sensors.timestamp_us;

  estimate.thigh_angle_deg = thigh_angle_deg - parameters.assist_imu_thigh_offset_deg;
  estimate.shank_angle_deg = shank_angle_deg - parameters.assist_imu_shank_offset_deg;

  const float raw_relative_angle_deg = shortestAngleErrorDeg(estimate.shank_angle_deg,
                                                             estimate.thigh_angle_deg);
  const float relative_angle_deg = parameters.assist_imu_relative_angle_sign * raw_relative_angle_deg;
  estimate.knee_angle_deg = fabsf(shortestAngleErrorDeg(relative_angle_deg,
                                                        parameters.knee_imu_straight_leg_offset_deg));

  if (!isfinite(estimate.knee_angle_deg)) {
    estimate.valid = false;
    estimate.knee_angle_deg = 0.0f;
  }
  return estimate;
}

}  // namespace exo
