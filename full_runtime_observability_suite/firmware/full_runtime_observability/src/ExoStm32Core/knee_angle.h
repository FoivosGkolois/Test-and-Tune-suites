#pragma once

#include <Arduino.h>

#include "sensor_readout.h"
#include "types.h"

namespace exo {

struct KneeAngleEstimate {
  bool valid = false;  // compatibility flag: true when this frame has usable two-IMU input.
  float knee_angle_deg = 0.0f;
  float thigh_angle_deg = 0.0f;
  float shank_angle_deg = 0.0f;
};

void resetKneeAngleProcessor();
float accelerationAngleDeg(const ImuMeasurement& imu, const RuntimeParameters& parameters);
KneeAngleEstimate estimateCalibratedKneeAngle(const SensorMeasurements& sensors,
                                              const RuntimeParameters& parameters);

}  // namespace exo
