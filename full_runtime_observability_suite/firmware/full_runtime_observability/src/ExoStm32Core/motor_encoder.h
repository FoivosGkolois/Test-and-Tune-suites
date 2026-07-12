#pragma once

#include <Arduino.h>

namespace exo {

// Motor encoder processing block.
// IN:  motor_encoder_ok, motor_encoder_raw, timestamp_us
// OUT: motor_angle_deg, motor_speed_deg_s
// Availability is represented only by SensorMeasurements::motor_encoder_ok.
struct MotorEncoderOutput {
  float motor_angle_deg = 0.0f;
  float motor_speed_deg_s = 0.0f;
};

void resetMotorEncoderProcessor();
MotorEncoderOutput updateMotorEncoder(bool motor_encoder_ok,
                                      uint16_t motor_encoder_raw,
                                      uint32_t timestamp_us);

}  // namespace exo
