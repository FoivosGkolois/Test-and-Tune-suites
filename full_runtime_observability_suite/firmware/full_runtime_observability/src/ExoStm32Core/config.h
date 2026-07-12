#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace exo {

// Board target: Arduino UNO Q STM32 side.
// Firmware role: deterministic acquisition, command validation, safety, and low-level motor layer.
// High-level EMG processing, gait logic, trial logging, and experiment management run on UNO Q Linux / laptop.

// Serial link used by the direct USB Serial Mode 1 wrappers.
// The final UNO Q Linux <-> STM32 deployment path is intentionally kept in a separate Bridge/RPC wrapper.
constexpr unsigned long SERIAL_BAUD_RATE = 921600;
constexpr uint32_t SAMPLE_PERIOD_US = 10000;  // 100 Hz
constexpr uint32_t COMMAND_TIMEOUT_MS = 250;
constexpr const char* FIRMWARE_CORE_VERSION = "0.6.19";

// Analog sensor pins.
constexpr int PIN_EMG_1 = A0;
constexpr int PIN_EMG_2 = A1;
constexpr int PIN_HEEL_FSR = A2;
constexpr int PIN_CABLE_TENSION_FSR = A3;

// I2C buses for Arduino UNO R4 WiFi hardware layout.
// Modulino Movement IMUs are daisy-chained on the Qwiic connector -> Wire1.
// AS5600 motor encoder is connected on the board SDA/SCL pins -> Wire.
#define EXO_IMU_I2C_BUS Wire1
#define EXO_ENCODER_I2C_BUS Wire

// Legacy alias: keep existing code/builds stable if another module still includes EXO_I2C_BUS.
#define EXO_I2C_BUS EXO_IMU_I2C_BUS

// Static I2C addresses.
constexpr uint8_t I2C_ADDRESS_THIGH_IMU = 0x6A;
constexpr uint8_t I2C_ADDRESS_SHANK_IMU = 0x6B;
constexpr uint8_t I2C_ADDRESS_AS5600 = 0x36;

// Wire1 / LSM6DSOX startup hardening.
// The IMUs are critical acquisition devices on the Qwiic/Wire1 bus. Timeouts and
// bounded retries prevent a stuck or slow Wire1 startup from blocking the control loop indefinitely.
constexpr uint32_t WIRE1_I2C_TIMEOUT_US = 3000;
constexpr uint32_t IMU_BOOT_RETRY_WINDOW_MS = 300;
constexpr uint32_t IMU_BOOT_RETRY_DELAY_MS = 20;
constexpr uint8_t IMU_BOOT_RETRY_MAX_ATTEMPTS = 16;
constexpr uint32_t IMU_RUNTIME_RECHECK_COOLDOWN_MS = 250;

// Runtime acquisition readiness hardening.
// These thresholds do not hide real sensor loss; they prevent a single transient I2C
// read miss from becoming a false/sticky public readiness failure.
constexpr uint8_t SENSOR_READ_FAIL_THRESHOLD = 3;
constexpr uint8_t SENSOR_READ_RECOVER_THRESHOLD = 3;

// SimpleFOC Mini / BLDC driver pins.
// The motor layer is SimpleFOC-only: safe effort -> q-axis voltage command.
constexpr int PIN_MOTOR_ENABLE = 8;
constexpr int PIN_MOTOR_IN3 = 9;
constexpr int PIN_MOTOR_IN2 = 10;
constexpr int PIN_MOTOR_IN1 = 11;

// Cable force estimate defaults.
// Runtime PARAM lines can override these values. A zero scale means the STM32 force estimate is neutral;
// Linux/GUI may still log raw ADC and apply calibrated conversion externally.
constexpr float CABLE_FORCE_SCALE_N_PER_RAW_DEFAULT = 0.0f;
constexpr float CABLE_FORCE_OFFSET_N_DEFAULT = 0.0f;
constexpr float CABLE_SLACK_THRESHOLD_N_DEFAULT = 5.0f;
constexpr float CABLE_OVERTENSION_LIMIT_N_DEFAULT = 80.0f;
constexpr float FSR_FIXED_RESISTOR_OHM_DEFAULT = 3300.0f;
constexpr int FSR_ADC_MAX_DEFAULT = 1023;

// Outer tension-control objectives.
// Assistance target is the cable tension requested while the assistance decision is active.
// Transparency band is the low-tension neutral zone used outside assistance:
//   below min -> wind to remove slack
//   above max -> unwind to reduce user-perceived damping
constexpr float ASSIST_TARGET_TENSION_N_DEFAULT = 25.0f;
constexpr float ASSIST_TARGET_FORCE_DEADBAND_N_DEFAULT = 0.5f;
constexpr float TRANSPARENCY_MIN_TENSION_N_DEFAULT = 4.5f;
constexpr float TRANSPARENCY_MAX_TENSION_N_DEFAULT = 6.5f;

// Assist target ramp defaults.
// The ramp shapes the requested cable-tension reference before the PI controller sees it.
// It does not read measured force, apply safety policy, or command the motor directly.
constexpr float ASSIST_RAMP_UP_N_PER_S_DEFAULT = 40.0f;
constexpr float ASSIST_RAMP_DOWN_N_PER_S_DEFAULT = 60.0f;

// STM32-side assistance decision defaults.
// Mode 0 = EMG + heel contact. Mode 1 = IMU knee-angle window.
constexpr int ASSIST_DECISION_MODE_DEFAULT = 0;
constexpr int ASSIST_EMG_WINDOW_SAMPLES_DEFAULT = 20;
constexpr float ASSIST_EMG_ACTIVE_THRESHOLD_ADC_RMS_DEFAULT = 35.0f;
constexpr int ASSIST_HEEL_CONTACT_ON_THRESHOLD_ADC_DEFAULT = 300;
constexpr int ASSIST_HEEL_CONTACT_OFF_THRESHOLD_ADC_DEFAULT = 220;
// Single-threshold heel contact processing uses this alias.
constexpr int ASSIST_HEEL_CONTACT_THRESHOLD_ADC_DEFAULT = ASSIST_HEEL_CONTACT_ON_THRESHOLD_ADC_DEFAULT;
constexpr float ASSIST_HEEL_CONTACT_THRESHOLD_N_DEFAULT = 2.75f;
constexpr float ASSIST_IMU_MIN_ASSIST_ANGLE_DEG_DEFAULT = 130.0f;
constexpr float ASSIST_IMU_MAX_ASSIST_ANGLE_DEG_DEFAULT = 175.0f;
constexpr float ASSIST_IMU_THIGH_OFFSET_DEG_DEFAULT = 0.0f;
constexpr float ASSIST_IMU_SHANK_OFFSET_DEG_DEFAULT = 0.0f;
constexpr float ASSIST_IMU_RELATIVE_ANGLE_SIGN_DEFAULT = -1.0f;

// Knee angle 2D sagittal-plane estimator defaults.
// These mirror the previously validated host-side 2-IMU tool and are PARAM-updatable.
constexpr int KNEE_IMU_ROTATION_AXIS_DEFAULT = 1;  // 0=x, 1=y, 2=z
constexpr float KNEE_IMU_GYRO_RATE_SIGN_DEFAULT = 1.0f;
constexpr float KNEE_IMU_ACC_AXIS_1_SIGN_DEFAULT = -1.0f;
constexpr float KNEE_IMU_ACC_AXIS_2_SIGN_DEFAULT = 1.0f;
constexpr float KNEE_IMU_STRAIGHT_LEG_OFFSET_DEG_DEFAULT = 0.0f;
constexpr float KNEE_IMU_GYRO_DEADBAND_DEG_S_DEFAULT = 1.0f;
constexpr float KNEE_IMU_THIGH_GYRO_BIAS_DEG_S_DEFAULT = 0.0f;
constexpr float KNEE_IMU_SHANK_GYRO_BIAS_DEG_S_DEFAULT = 0.0f;
constexpr float KNEE_IMU_FILTER_ALPHA_STABLE_DEFAULT = 0.90f;
constexpr float KNEE_IMU_FILTER_ALPHA_DYNAMIC_DEFAULT = 0.975f;
constexpr float KNEE_IMU_ACC_FULL_TRUST_DEVIATION_G_DEFAULT = 0.06f;
constexpr float KNEE_IMU_ACC_NO_TRUST_DEVIATION_G_DEFAULT = 0.30f;
constexpr float KNEE_IMU_MAX_ACCEL_CORRECTION_DEG_DEFAULT = 10.0f;

// Force PID defaults.
// The outer tension controller outputs normalized requested effort in [-1, +1], not raw PWM.
constexpr float TENSION_KP_FORCE = 0.0314f;
constexpr float TENSION_KI_FORCE = 0.0f;
constexpr float TENSION_KD_FORCE = 0.0f;
constexpr float TENSION_INTEGRAL_LIMIT_EFFORT = 0.25f;

// SimpleFOC q-voltage motor-driver defaults.
constexpr int MOTOR_DRIVER_POLE_PAIRS_DEFAULT = 11;
constexpr float MOTOR_DRIVER_Q_VOLTAGE_LIMIT_V_DEFAULT = 3.0f;
constexpr float MOTOR_DRIVER_SUPPLY_VOLTAGE_V_DEFAULT = 12.0f;
constexpr float MOTOR_DRIVER_EFFORT_DEADBAND_DEFAULT = 0.03f;
constexpr bool MOTOR_DRIVER_DIRECTION_INVERTED_DEFAULT = false;
constexpr float MOTOR_DRIVER_ALIGNMENT_VOLTAGE_V_DEFAULT = 2.0f;

// Motor encoder conversion and knee extension safety.
constexpr float AS5600_COUNTS_PER_REV = 4096.0f;
constexpr float MOTOR_ENCODER_ZERO_OFFSET_DEG = 0.0f;
constexpr float KNEE_EXTENSION_LIMIT_DEG_DEFAULT = 180.0f;
constexpr float MIN_VALID_DT_S = 0.001f;
constexpr float MAX_VALID_DT_S = 0.250f;

// Optional boot behavior.
constexpr uint32_t SERIAL_WAIT_TIMEOUT_MS = 3000;

}  // namespace exo
