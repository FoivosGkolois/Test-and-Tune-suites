#include "motor_driver.h"

#include <math.h>

#include "as5600_encoder_service.h"
#include "config.h"
#include "full_runtime_observability.h"

#if __has_include(<SimpleFOC.h>)
#include <SimpleFOC.h>
#define EXO_HAS_SIMPLEFOC 1
#else
#define EXO_HAS_SIMPLEFOC 0
#endif

namespace exo {
namespace {

constexpr float EFFORT_EPSILON = 1.0e-6f;
constexpr float Q_VOLTAGE_EPSILON = 1.0e-6f;

#if EXO_HAS_SIMPLEFOC
BLDCMotor* motor = nullptr;
BLDCDriver3PWM* driver = nullptr;
MagneticSensorI2C* sensor = nullptr;
#endif

MotorDriverState motor_state = MotorDriverState::DISABLED;
bool simplefoc_initialized = false;
bool motor_enabled = false;
bool driver_initialized = false;
bool motor_initialized = false;
bool foc_initialized = false;
bool failed_init_shutdown_done = false;
float q_voltage_cmd = 0.0f;
float last_q_voltage_limit_V = MOTOR_DRIVER_Q_VOLTAGE_LIMIT_V_DEFAULT;
MotorDriverOutput last_output;

float clampFloat(float value, float low, float high) {
  if (value < low) {
    return low;
  }
  if (value > high) {
    return high;
  }
  return value;
}

bool finiteFloat(float value) { return isfinite(value); }

bool validMotorConfig(const MotorDriverParameters& config) {
  return config.motor_pole_pairs > 0 &&
         finiteFloat(config.q_voltage_limit_V) && config.q_voltage_limit_V > 0.0f &&
         finiteFloat(config.supply_voltage_V) && config.supply_voltage_V > 0.0f &&
         config.q_voltage_limit_V <= config.supply_voltage_V &&
         finiteFloat(config.effort_deadband) && config.effort_deadband >= 0.0f &&
         finiteFloat(config.alignment_voltage_V) && config.alignment_voltage_V > 0.0f &&
         config.alignment_voltage_V <= config.supply_voltage_V;
}

MotorDirection directionFromQVoltage(float q_voltage) {
  if (fabsf(q_voltage) <= Q_VOLTAGE_EPSILON) {
    return MotorDirection::OFF;
  }
  return q_voltage > 0.0f ? MotorDirection::WIND : MotorDirection::UNWIND;
}

int qVoltageToTelemetryPwm(float q_voltage, float q_limit) {
  if (q_limit <= Q_VOLTAGE_EPSILON) {
    return 0;
  }
  const float magnitude = clampFloat(fabsf(q_voltage) / q_limit, 0.0f, 1.0f);
  return static_cast<int>(magnitude * 255.0f + 0.5f);
}

void publishOutput(float normalized_effort, bool output_was_blocked) {
  last_output.command.normalized_effort = normalized_effort;
  last_output.command.q_voltage_cmd = q_voltage_cmd;
  last_output.command.pwm = qVoltageToTelemetryPwm(q_voltage_cmd, last_q_voltage_limit_V);
  last_output.command.direction = directionFromQVoltage(q_voltage_cmd);
  last_output.command.motor_state = motor_state;
  last_output.command.simplefoc_initialized = simplefoc_initialized;
  last_output.command.motor_enabled = motor_enabled;
  last_output.motor_output_was_blocked = output_was_blocked;
}

void disablePhysicalMotorOutput() {
  q_voltage_cmd = 0.0f;
  motor_enabled = false;
  setAs5600SimpleFocSnapshotActive(false);
  pinMode(PIN_MOTOR_ENABLE, OUTPUT);
  digitalWrite(PIN_MOTOR_ENABLE, LOW);
}

void disableInitializedSimpleFocOutput() {
  disablePhysicalMotorOutput();
#if EXO_HAS_SIMPLEFOC
  if (foc_initialized && motor != nullptr) {
    motor->move(0.0f);
    motor->disable();
  }
#endif
}

void latchInitializationFailure() {
  obsNoteFaultCleanup();
  obsSetStage("FAULT_CLEANUP_ENTER");
  if (!failed_init_shutdown_done) {
    disablePhysicalMotorOutput();
    failed_init_shutdown_done = true;
  }
  q_voltage_cmd = 0.0f;
  motor_enabled = false;
  setAs5600SimpleFocSnapshotActive(false);
  motor_state = MotorDriverState::FAULT;
  obsSetStage("FAULT_CLEANUP_EXIT");
}

bool initializeSimpleFocOnce(const MotorDriverParameters& config) {
  if (simplefoc_initialized) {
    return true;
  }

#if EXO_HAS_SIMPLEFOC
  obsNoteMotorInitAttempt();
  motor_state = MotorDriverState::INITIALIZING;
  if (sensor == nullptr) {
    sensor = new MagneticSensorI2C(AS5600_I2C);
    sensor->init(&EXO_ENCODER_I2C_BUS);
  }
  if (driver == nullptr) {
    driver = new BLDCDriver3PWM(PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_MOTOR_IN3, PIN_MOTOR_ENABLE);
  }
  if (motor == nullptr) {
    motor = new BLDCMotor(config.motor_pole_pairs);
  }

  if (!driver_initialized) {
    driver->voltage_power_supply = config.supply_voltage_V;
    driver->voltage_limit = config.supply_voltage_V;
    obsSetStage("DRIVER_INIT_ENTER");
    const bool driver_ok = driver->init();
    obsSetStage("DRIVER_INIT_EXIT");
    if (!driver_ok) {
      return false;
    }
    driver_initialized = true;
  }

  if (!motor_initialized) {
    motor->linkSensor(sensor);
    motor->linkDriver(driver);
    motor->torque_controller = TorqueControlType::voltage;
    motor->controller = MotionControlType::torque;
    motor->voltage_limit = config.q_voltage_limit_V;
    motor->voltage_sensor_align = config.alignment_voltage_V;
    obsSetStage("MOTOR_INIT_ENTER");
    const bool motor_ok = motor->init();
    obsSetStage("MOTOR_INIT_EXIT");
    if (!motor_ok) {
      return false;
    }
    motor_initialized = true;
  }
  if (!foc_initialized) {
    obsSetStage("INIT_FOC_ENTER");
    const bool foc_ok = motor->initFOC();
    obsSetStage("INIT_FOC_EXIT");
    if (!foc_ok) {
      return false;
    }
    foc_initialized = true;
  }

  simplefoc_initialized = true;
  return true;
#else
  (void)config;
  return false;
#endif
}

}  // namespace

void initializeMotorDriver() {
  setAs5600SimpleFocSnapshotActive(false);
  q_voltage_cmd = 0.0f;
  last_q_voltage_limit_V = MOTOR_DRIVER_Q_VOLTAGE_LIMIT_V_DEFAULT;
  motor_state = MotorDriverState::DISABLED;
  motor_enabled = false;
  simplefoc_initialized = false;
  driver_initialized = false;
  motor_initialized = false;
  foc_initialized = false;
  failed_init_shutdown_done = false;
  disablePhysicalMotorOutput();
  publishOutput(0.0f, false);
}

void disableMotorOutput() {
  disableInitializedSimpleFocOutput();
  failed_init_shutdown_done = false;
  motor_state = MotorDriverState::DISABLED;
  publishOutput(0.0f, false);
}

MotorDriverOutput updateMotorDriverTarget(float safe_effort_cmd,
                                          bool motor_driver_enable_request,
                                          const RuntimeParameters& parameters) {
  const MotorDriverParameters& config = parameters.motor_driver;
  last_q_voltage_limit_V = config.q_voltage_limit_V;

  float effort = finiteFloat(safe_effort_cmd) ? clampFloat(safe_effort_cmd, -1.0f, 1.0f) : 0.0f;
  if (fabsf(effort) < config.effort_deadband) {
    effort = 0.0f;
  }

  if (!motor_driver_enable_request) {
    disableInitializedSimpleFocOutput();
    failed_init_shutdown_done = false;
    motor_state = MotorDriverState::DISABLED;
    publishOutput(0.0f, fabsf(effort) > EFFORT_EPSILON);
    return last_output;
  }

  if (motor_state == MotorDriverState::FAULT) {
    latchInitializationFailure();
    publishOutput(0.0f, fabsf(effort) > EFFORT_EPSILON);
    return last_output;
  }

  if (!validMotorConfig(config)) {
    latchInitializationFailure();
    publishOutput(0.0f, fabsf(effort) > EFFORT_EPSILON);
    return last_output;
  }

  if (!simplefoc_initialized) {
    motor_state = MotorDriverState::INIT_REQUIRED;
    if (!initializeSimpleFocOnce(config)) {
      latchInitializationFailure();
      publishOutput(0.0f, fabsf(effort) > EFFORT_EPSILON);
      return last_output;
    }
  }

#if EXO_HAS_SIMPLEFOC
  if (foc_initialized && motor != nullptr) {
    motor->enable();
  }
#endif
  motor_enabled = true;
  motor_state = MotorDriverState::READY;
  setAs5600SimpleFocSnapshotActive(true);
#if EXO_HAS_SIMPLEFOC
  if (sensor != nullptr) {
    publishAs5600SimpleFocAngleRad(sensor->getAngle(), micros());
  }
#endif

  q_voltage_cmd = effort * config.q_voltage_limit_V;
  if (config.direction_inverted) {
    q_voltage_cmd = -q_voltage_cmd;
  }
  q_voltage_cmd = clampFloat(q_voltage_cmd, -config.q_voltage_limit_V, config.q_voltage_limit_V);
  publishOutput(effort, false);
  return last_output;
}

void serviceMotorDriverFast() {
#if EXO_HAS_SIMPLEFOC
  if (motor_state == MotorDriverState::READY && motor_enabled &&
      simplefoc_initialized && foc_initialized && motor != nullptr) {
    motor->loopFOC();
    if (sensor != nullptr) {
      publishAs5600SimpleFocAngleRad(sensor->getAngle(), micros());
    }
    motor->move(q_voltage_cmd);
  }
#endif
}

MotorDriverOutput getLastMotorDriverOutput() { return last_output; }

}  // namespace exo
