#pragma once

#include <Arduino.h>

namespace exo {

struct ImuMeasurement {
  bool ok = false;
  const char* failure_reason = "not_configured";

  int16_t ax_raw = 0;
  int16_t ay_raw = 0;
  int16_t az_raw = 0;
  int16_t gx_raw = 0;
  int16_t gy_raw = 0;
  int16_t gz_raw = 0;

  float ax_g = 0.0f;
  float ay_g = 0.0f;
  float az_g = 0.0f;
  float gx_dps = 0.0f;
  float gy_dps = 0.0f;
  float gz_dps = 0.0f;
};

struct SensorMeasurements {
  uint32_t sample_index = 0;
  uint32_t timestamp_us = 0;

  int emg_1_raw_adc = 0;
  int emg_2_raw_adc = 0;
  int heel_force_raw_adc = 0;
  int cable_force_raw_adc = 0;

  ImuMeasurement thigh_imu;
  ImuMeasurement shank_imu;

  bool motor_encoder_ok = false;
  uint16_t motor_encoder_raw = 0;
};

void initializeSensorReadout();
void refreshSensorDiscovery();
void printSensorDiscovery(Stream& output);
SensorMeasurements readSensors(uint32_t sample_index);

}  // namespace exo
