/*
  06K_serial_first_gui_ready_controller.ino

  GUI-ready SimpleFOC diagnostic/control firmware for the knee-exoskeleton
  BLDC winding actuator.

  Design constraints:
    - Keep PID/controller math isolated in MotorPidController.h.
    - Main sketch owns SimpleFOC setup, AS5600 sampling, serial protocol,
      safety/fault handling and log output.
    - No current sensing: effort values are q-axis voltage commands/limits,
      not real current or torque limits.

  Hardware:
    D9  -> SimpleFOC Mini IN1
    D10 -> SimpleFOC Mini IN2
    D11 -> SimpleFOC Mini IN3
    D8  -> SimpleFOC Mini EN
    D6  -> SimpleFOC Mini nFT (verify against wiring before bench testing)
    D5  -> SimpleFOC Mini nRT (verify against wiring before bench testing)
    A0  -> optional analog force/tension sensor signal
    nSP -> 3.3V HIGH
    AS5600 on default I2C
*/

#include <Arduino.h>
#include <SimpleFOC.h>
#include <math.h>
#include "MotorPidController.h"

const uint8_t PIN_PWM_A = 9;
const uint8_t PIN_PWM_B = 10;
const uint8_t PIN_PWM_C = 11;
const uint8_t PIN_EN    = 8;
const uint8_t PIN_NFT   = 6;
const uint8_t PIN_NRT   = 5;
const uint8_t PIN_FORCE = A0;

const float DEFAULT_SUPPLY_VOLTAGE_V = 24.0f;
const float MIN_SUPPLY_VOLTAGE_V = 8.0f;
const float MAX_SUPPLY_VOLTAGE_V = 35.0f;
float supplyVoltageV = DEFAULT_SUPPLY_VOLTAGE_V;
const int DEFAULT_MOTOR_POLE_PAIRS = 11;
const float DEFAULT_MOTOR_PHASE_RESISTANCE_OHM = 7.2f;
const float DEFAULT_MOTOR_KV_RPM_PER_V = 61.0f;
int motorPolePairs = DEFAULT_MOTOR_POLE_PAIRS;
float motorPhaseResistanceOhm = DEFAULT_MOTOR_PHASE_RESISTANCE_OHM;
float motorKvRpmPerVolt = DEFAULT_MOTOR_KV_RPM_PER_V;

const float MIN_EFFORT_LIMIT_V = 0.05f;
const float MAX_EFFORT_LIMIT_V = 4.0f;
// Direct pulse characterization intentionally has its own limits.
// Range rationale: low-energy bench pulses must be large enough to reveal
// static friction/stick-slip, but still remain below continuous drive levels.
// These values are q-axis voltage commands, not current/torque/force limits.
const float PULSE_MIN_Q_V = 0.0f;
const float PULSE_MAX_Q_V = MAX_EFFORT_LIMIT_V;
const float PULSE_MOTION_THRESHOLD_RAD = 0.005f;
const float PULSE_MAX_ABS_DELTA_RAD = 0.20f;

// Optional analog force/tension sensor path. Disabled by default.
// Calibration is intentionally simple and explicit: force_N = max(0, (raw - zero_raw) * N_per_raw).
// This is not a universal FSR calibration; it is a bench characterization hook.
bool forceSensorEnabled = false;
float forceZeroRaw = 0.0f;
float forceNewtonPerRaw = 0.10f;
float forcePeakAbortN = 40.0f;

const unsigned long PULSE_NEUTRALIZE_MS = 8;
const float MIN_DURATION_S = 0.2f;
const float MAX_DURATION_S = 60.0f;
const float MAX_ABS_DELTA_RAD = 100.0f;

const unsigned long CONTROL_PERIOD_US = 1000;
const unsigned long LOG_PERIOD_MS = 100;
const unsigned long HEARTBEAT_PERIOD_MS = 1000;
const unsigned long STARTUP_HEARTBEAT_WINDOW_MS = 3000;
const bool ENABLE_STARTUP_HEARTBEAT = true;

// Measured direction map from earlier working tests:
// +Q decreases AS5600 angle, -Q increases AS5600 angle.
// Therefore positive logical angle command needs negative q-axis voltage.
int controlSign = -1;

float effortLimitV = 1.0f;

MotorPidConfig positionPidConfig = {0.03f, 0.0f, 0.0f, 0.20f, 0.0f, 0.0f, 0.02f};
MotorPidConfig velocityPidConfig = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
MotorPidController positionPid;
MotorPidController velocityPid;

float feedforwardV = 0.0f;
float driveFloorV = 0.0f;
float qSlewRateVPerS = 0.50f;
float velocityFilterTauS = 0.04f;

float wrongDirectionAbortRad = 0.35f;
float overshootAbortRad = 0.50f;
float trackingAbortRad = 3.00f;
float saturationRatio = 0.95f;
unsigned long saturationAbortMs = 700;

bool sensorReady = false;
bool driverReady = false;
bool motorReady = false;
bool focReady = false;
bool faultLatched = false;
bool heartbeatEnabled = false;  // continuous heartbeat is off by default to avoid log spam

unsigned long lastHeartbeatMs = 0;
String inputLine;

void printHeartbeatLine();

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCMotor motor = BLDCMotor(DEFAULT_MOTOR_POLE_PAIRS, DEFAULT_MOTOR_PHASE_RESISTANCE_OHM, DEFAULT_MOTOR_KV_RPM_PER_V);
BLDCDriver3PWM driver = BLDCDriver3PWM(PIN_PWM_A, PIN_PWM_B, PIN_PWM_C, PIN_EN);

float clampFloat(float x, float lo, float hi);

int readNft() { return digitalRead(PIN_NFT); }

float readForceRaw() {
  return (float)analogRead(PIN_FORCE);
}

float forceRawToNewton(float raw) {
  float f = (raw - forceZeroRaw) * forceNewtonPerRaw;
  if (f < 0.0f) f = 0.0f;
  return f;
}

float readForceN() {
  if (!forceSensorEnabled) return 0.0f;
  return forceRawToNewton(readForceRaw());
}

void printForceSample() {
  float raw = readForceRaw();
  float n = forceRawToNewton(raw);
  Serial.print("FORCE_SAMPLE,tMs="); Serial.print(millis());
  Serial.print(",enabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",raw="); Serial.print(raw, 1);
  Serial.print(",forceN="); Serial.print(n, 4);
  Serial.print(",zeroRaw="); Serial.print(forceZeroRaw, 1);
  Serial.print(",newtonPerRaw="); Serial.print(forceNewtonPerRaw, 6);
  Serial.print(",peakAbortN="); Serial.println(forcePeakAbortN, 3);
}

void setForceConfig(float enabled, float zeroRaw, float newtonPerRaw, float peakAbortN) {
  forceSensorEnabled = enabled >= 0.5f;
  forceZeroRaw = clampFloat(zeroRaw, 0.0f, 4095.0f);
  forceNewtonPerRaw = clampFloat(newtonPerRaw, 0.0f, 10.0f);
  forcePeakAbortN = clampFloat(peakAbortN, 0.1f, 500.0f);
  Serial.print("FORCE_CONFIG_SET,enabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",zeroRaw="); Serial.print(forceZeroRaw, 1);
  Serial.print(",newtonPerRaw="); Serial.print(forceNewtonPerRaw, 6);
  Serial.print(",peakAbortN="); Serial.println(forcePeakAbortN, 3);
}


float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

float signFloat(float x) {
  if (x > 0.0f) return 1.0f;
  if (x < 0.0f) return -1.0f;
  return 0.0f;
}

float raisedCosinePosition(float u) {
  u = clampFloat(u, 0.0f, 1.0f);
  return u - sinf(_2PI * u) / _2PI;
}

float raisedCosineVelocityScale(float u) {
  u = clampFloat(u, 0.0f, 1.0f);
  return 1.0f - cosf(_2PI * u);
}

void forceOutputsOff() {
  analogWrite(PIN_PWM_A, 0);
  analogWrite(PIN_PWM_B, 0);
  analogWrite(PIN_PWM_C, 0);
  digitalWrite(PIN_EN, LOW);
}

void clearStateFlags() {
  sensorReady = false;
  driverReady = false;
  motorReady = false;
  focReady = false;
}

void configureControllerDefaults() {
  positionPid.configure(positionPidConfig);
  velocityPid.configure(velocityPidConfig);
}

void resetControllers() {
  positionPid.reset();
  velocityPid.reset();
}

void ensureSensor() {
  if (!sensorReady) {
    sensor.init();
    sensorReady = true;
    motor.linkSensor(&sensor);
  }
}

void updateSensor() {
  ensureSensor();
  sensor.update();
}

float readAngle() {
  updateSensor();
  return sensor.getAngle();
}

void printStatus(const char* label) {
  float angle = NAN;
  float velocity = NAN;

  if (sensorReady) {
    sensor.update();
    angle = sensor.getAngle();
    velocity = sensor.getVelocity();
  }

  Serial.print(label);
  Serial.print(",tMs="); Serial.print(millis());
  Serial.print(",nFT="); Serial.print(readNft());
  Serial.print(",EN="); Serial.print(digitalRead(PIN_EN));
  Serial.print(",supplyV="); Serial.print(supplyVoltageV, 2);
  Serial.print(",motorPolePairs="); Serial.print(motorPolePairs);
  Serial.print(",motorPhaseResistanceOhm="); Serial.print(motorPhaseResistanceOhm, 4);
  Serial.print(",motorKvRpmPerV="); Serial.print(motorKvRpmPerVolt, 4);
  Serial.print(",forceEnabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",forceRaw="); Serial.print(readForceRaw(), 1);
  Serial.print(",forceN="); Serial.print(readForceN(), 4);
  Serial.print(",forcePeakAbortN="); Serial.print(forcePeakAbortN, 3);
  Serial.print(",effortLimitV="); Serial.print(effortLimitV, 3);
  Serial.print(",controlSign="); Serial.print(controlSign);
  Serial.print(",kpPos="); Serial.print(positionPid.kp(), 4);
  Serial.print(",kiPos="); Serial.print(positionPid.ki(), 4);
  Serial.print(",kdPos="); Serial.print(positionPid.kd(), 4);
  Serial.print(",kpVel="); Serial.print(velocityPid.kp(), 4);
  Serial.print(",kiVel="); Serial.print(velocityPid.ki(), 4);
  Serial.print(",kdVel="); Serial.print(velocityPid.kd(), 4);
  Serial.print(",pidPosOutLimitV="); Serial.print(positionPid.outputLimit(), 4);
  Serial.print(",pidVelOutLimitV="); Serial.print(velocityPid.outputLimit(), 4);
  Serial.print(",posIntegralLimit="); Serial.print(positionPid.integralLimit(), 4);
  Serial.print(",velIntegralLimit="); Serial.print(velocityPid.integralLimit(), 4);
  Serial.print(",posDeadbandRad="); Serial.print(positionPid.deadband(), 4);
  Serial.print(",velDeadbandRadS="); Serial.print(velocityPid.deadband(), 4);
  Serial.print(",posDerivativeTauS="); Serial.print(positionPid.derivativeTauS(), 4);
  Serial.print(",velDerivativeTauS="); Serial.print(velocityPid.derivativeTauS(), 4);
  Serial.print(",ffV="); Serial.print(feedforwardV, 4);
  Serial.print(",driveFloorV="); Serial.print(driveFloorV, 4);
  Serial.print(",qSlewRateVPerS="); Serial.print(qSlewRateVPerS, 4);
  Serial.print(",angleRad="); Serial.print(angle, 6);
  Serial.print(",velocityRadS="); Serial.print(velocity, 6);
  Serial.print(",sensorReady="); Serial.print(sensorReady);
  Serial.print(",driverReady="); Serial.print(driverReady);
  Serial.print(",motorReady="); Serial.print(motorReady);
  Serial.print(",focReady="); Serial.print(focReady);
  Serial.print(",faultLatched="); Serial.print(faultLatched);
  Serial.print(",heartbeat="); Serial.println(heartbeatEnabled);
}

void disableMotor(const char* reason) {
  if (motorReady) {
    motor.move(0.0f);
    motor.disable();
  }
  forceOutputsOff();
  Serial.print("MOTOR_DISABLED,reason=");
  Serial.println(reason);
}

void resetDriverAndState() {
  disableMotor("manual_reset_debug_only");

  digitalWrite(PIN_NRT, LOW);
  delay(20);
  digitalWrite(PIN_NRT, HIGH);
  delay(120);

  faultLatched = (readNft() == LOW);
  clearStateFlags();
  printStatus("RESET_DONE");
}

void setSupplyVoltage(float requestedV) {
  if (driverReady || motorReady || focReady) {
    Serial.println("ERR,supply_voltage_locked_after_init,power_cycle_required");
    return;
  }
  supplyVoltageV = clampFloat(requestedV, MIN_SUPPLY_VOLTAGE_V, MAX_SUPPLY_VOLTAGE_V);
  Serial.print("SUPPLY_SET,supplyV=");
  Serial.println(supplyVoltageV, 2);
}

void setMotorConfig(float polePairsInput, float phaseResistanceOhmInput, float kvRpmPerVoltInput) {
  if (driverReady || motorReady || focReady) {
    Serial.println("ERR,motor_config_locked_after_init,power_cycle_required");
    return;
  }

  motorPolePairs = (int)clampFloat(roundf(polePairsInput), 1.0f, 50.0f);
  motorPhaseResistanceOhm = clampFloat(phaseResistanceOhmInput, 0.01f, 200.0f);
  motorKvRpmPerVolt = clampFloat(kvRpmPerVoltInput, 1.0f, 1000.0f);

  // SimpleFOC motor model parameters are configured before initFOC.
  // Changing them after alignment is intentionally blocked above.
  motor.pole_pairs = motorPolePairs;
  motor.phase_resistance = motorPhaseResistanceOhm;
  motor.KV_rating = motorKvRpmPerVolt;

  Serial.print("MOTOR_CONFIG_SET,polePairs="); Serial.print(motorPolePairs);
  Serial.print(",phaseResistanceOhm="); Serial.print(motorPhaseResistanceOhm, 4);
  Serial.print(",kvRpmPerV="); Serial.println(motorKvRpmPerVolt, 4);
}

void applyEffortLimit(float v) {
  effortLimitV = clampFloat(v, MIN_EFFORT_LIMIT_V, MAX_EFFORT_LIMIT_V);
  driver.voltage_limit = effortLimitV;
  motor.voltage_limit = effortLimitV;

  Serial.print("EFFORT_LIMIT_SET,effortLimitV=");
  Serial.println(effortLimitV, 3);
}

void initFocClean() {
  disableMotor("pre_init");
  clearStateFlags();

  Serial.println("INIT_BEGIN");
  printStatus("BEFORE_INIT");

  ensureSensor();
  printStatus("AFTER_SENSOR_INIT");

  motor.pole_pairs = motorPolePairs;
  motor.phase_resistance = motorPhaseResistanceOhm;
  motor.KV_rating = motorKvRpmPerVolt;

  driver.voltage_power_supply = supplyVoltageV;
  driver.voltage_limit = effortLimitV;
  driver.init();
  driverReady = true;

  motor.linkDriver(&driver);
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.voltage_limit = effortLimitV;
  motor.voltage_sensor_align = 1.0f;

  motor.init();
  motorReady = true;
  printStatus("AFTER_MOTOR_INIT");

  motor.initFOC();
  focReady = true;
  faultLatched = (readNft() == LOW);

  printStatus("AFTER_INIT_FOC");
  Serial.println("INIT_END");
}

void printSensorSample() {
  updateSensor();
  Serial.print("SENSOR,tMs=");
  Serial.print(millis());
  Serial.print(",angleRad=");
  Serial.print(sensor.getAngle(), 6);
  Serial.print(",velocityRadS=");
  Serial.println(sensor.getVelocity(), 6);
}

float applySlewLimit(float requestedQ, float previousQ, float dt) {
  float maxStep = qSlewRateVPerS * dt;
  float step = clampFloat(requestedQ - previousQ, -maxStep, maxStep);
  return previousQ + step;
}

bool hostStopRequestedDuringMotion() {
  bool stop = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '0' || c == '!') stop = true;
  }
  if (stop) {
    Serial.println("HOST_STOP_RX,during_motion=1");
  }
  return stop;
}

void printMotionHeader() {
  Serial.println("MOVE_LOG_HEADER,t_ms,nFT,effort_limit_v,cmd_delta_rad,duration_s,start_angle_rad,target_final_rad,u,pos_profile,vel_scale,desired_angle_rad,angle_rad,measured_delta_rad,pos_error_rad,desired_velocity_rad_s,filtered_velocity_rad_s,velocity_error_rad_s,drive_floor_v,ff_cmd_v,pos_cmd_v,vel_cmd_v,q_unsat_v,q_cmd_v,progress_pct");
}

void logMotionRow(unsigned long tMs,
                  float cmdDelta,
                  float durationS,
                  float startAngle,
                  float finalTarget,
                  float u,
                  float posProfile,
                  float velScale,
                  float desiredAngle,
                  float angle,
                  float measuredDelta,
                  float posError,
                  float desiredVelocity,
                  float filteredVelocity,
                  float velocityError,
                  float driveFloorCmd,
                  float ffCmd,
                  float posCmd,
                  float velCmd,
                  float qUnsat,
                  float qCmd,
                  float progressPct) {
  Serial.print("MOVE_LOG,");
  Serial.print(tMs); Serial.print(",");
  Serial.print(readNft()); Serial.print(",");
  Serial.print(effortLimitV, 3); Serial.print(",");
  Serial.print(cmdDelta, 6); Serial.print(",");
  Serial.print(durationS, 3); Serial.print(",");
  Serial.print(startAngle, 6); Serial.print(",");
  Serial.print(finalTarget, 6); Serial.print(",");
  Serial.print(u, 5); Serial.print(",");
  Serial.print(posProfile, 5); Serial.print(",");
  Serial.print(velScale, 5); Serial.print(",");
  Serial.print(desiredAngle, 6); Serial.print(",");
  Serial.print(angle, 6); Serial.print(",");
  Serial.print(measuredDelta, 6); Serial.print(",");
  Serial.print(posError, 6); Serial.print(",");
  Serial.print(desiredVelocity, 6); Serial.print(",");
  Serial.print(filteredVelocity, 6); Serial.print(",");
  Serial.print(velocityError, 6); Serial.print(",");
  Serial.print(driveFloorCmd, 4); Serial.print(",");
  Serial.print(ffCmd, 4); Serial.print(",");
  Serial.print(posCmd, 4); Serial.print(",");
  Serial.print(velCmd, 4); Serial.print(",");
  Serial.print(qUnsat, 4); Serial.print(",");
  Serial.print(qCmd, 4); Serial.print(",");
  Serial.println(progressPct, 2);
}

void abortMove(const char* reason, unsigned long elapsedMs) {
  Serial.print("MOVE_ABORT,reason=");
  Serial.print(reason);
  Serial.print(",tMs=");
  Serial.println(elapsedMs);
  disableMotor(reason);
}

void printSpeedHeader() {
  Serial.println("SPEED_LOG_HEADER,t_ms,nFT,direction,duration_s,effort_v,q_cmd_v,start_angle_rad,angle_rad,delta_rad,raw_velocity_rad_s,filtered_velocity_rad_s,avg_velocity_rad_s");
}

void runSpeedCharacterization(float directionInput, float durationS, float requestedEffortV, float maxDeltaAbortRad = 0.0f) {
  if (!focReady) {
    Serial.println("SPEED_ABORT,reason=foc_not_ready");
    return;
  }

  if (faultLatched || readNft() == LOW) {
    Serial.println("SPEED_ABORT,reason=fault_before_speed_test");
    return;
  }

  float direction = signFloat(directionInput);
  if (direction == 0.0f) {
    Serial.println("SPEED_ABORT,reason=bad_direction,use=V <1|-1> <duration_s> <effort_v>");
    return;
  }

  durationS = clampFloat(durationS, 0.05f, 10.0f);
  float effortV = clampFloat(fabs(requestedEffortV), MIN_EFFORT_LIMIT_V, MAX_EFFORT_LIMIT_V);
  applyEffortLimit(effortV);

  float qCmd = (float)controlSign * direction * effortV;

  float startAngle = readAngle();
  float previousAngle = startAngle;
  float filteredVelocity = 0.0f;
  float maxAbsVelocity = 0.0f;
  float maxAbsDelta = 0.0f;
  float maxAbsQ = fabs(qCmd);
  float forceStartN = readForceN();
  float forcePeakN = forceStartN;
  float forceFinalN = forceStartN;
  // v14.9.3 policy: in no-force-sensor mode, VA/V tests are intentionally unrestricted
  // by motor-angle delta. Angle-delta abort is active only when the optional force/tension
  // sensor path is explicitly enabled. Non-positive maxDeltaAbortRad disables it.
  bool maxDeltaAbortEnabled = forceSensorEnabled && (maxDeltaAbortRad > 0.0005f);
  maxDeltaAbortRad = maxDeltaAbortEnabled ? clampFloat(maxDeltaAbortRad, 0.001f, 100.0f) : 0.0f;

  Serial.print("SPEED_BEGIN,direction=");
  Serial.print(direction, 0);
  Serial.print(",durationS=");
  Serial.print(durationS, 3);
  Serial.print(",effortV=");
  Serial.print(effortV, 3);
  Serial.print(",qCmdV=");
  Serial.print(qCmd, 4);
  Serial.print(",controlSign=");
  Serial.print(controlSign);
  Serial.print(",maxDeltaAbortRad="); Serial.print(maxDeltaAbortRad, 6);
  Serial.print(",forceStartN="); Serial.print(forceStartN, 4);
  Serial.print(",startAngleRad=");
  Serial.println(startAngle, 6);

  printSpeedHeader();

  motor.enable();
  digitalWrite(PIN_EN, HIGH);

  unsigned long durationMs = (unsigned long)(durationS * 1000.0f);
  unsigned long t0Ms = millis();
  unsigned long lastLogMs = 0;
  unsigned long lastControlUs = micros();

  while (millis() - t0Ms <= durationMs) {
    if (hostStopRequestedDuringMotion()) {
      Serial.print("SPEED_ABORT,reason=host_stop,tMs=");
      Serial.println(millis() - t0Ms);
      disableMotor("host_stop_during_speed_test");
      return;
    }

    unsigned long nowUs = micros();
    float dt = (float)(nowUs - lastControlUs) * 1e-6f;

    if (dt < (float)CONTROL_PERIOD_US * 1e-6f) {
      motor.loopFOC();
      continue;
    }

    lastControlUs = nowUs;
    dt = clampFloat(dt, 0.0001f, 0.02f);

    motor.loopFOC();
    motor.move(qCmd);

    updateSensor();

    unsigned long elapsedMs = millis() - t0Ms;
    float angle = sensor.getAngle();
    float delta = angle - startAngle;
    float rawVelocity = (angle - previousAngle) / dt;
    previousAngle = angle;

    float alpha = dt / (velocityFilterTauS + dt);
    filteredVelocity += alpha * (rawVelocity - filteredVelocity);

    float avgVelocity = elapsedMs > 0 ? delta / ((float)elapsedMs * 1e-3f) : 0.0f;

    if (fabs(filteredVelocity) > maxAbsVelocity) maxAbsVelocity = fabs(filteredVelocity);
    if (fabs(delta) > maxAbsDelta) maxAbsDelta = fabs(delta);
    float forceNow = readForceN();
    if (forceNow > forcePeakN) forcePeakN = forceNow;
    forceFinalN = forceNow;

    if (maxDeltaAbortEnabled && maxAbsDelta > maxDeltaAbortRad) {
      Serial.print("SPEED_ABORT,reason=max_delta_abort,tMs=");
      Serial.print(elapsedMs);
      Serial.print(",maxAbsDeltaRad="); Serial.print(maxAbsDelta, 6);
      Serial.print(",maxDeltaAbortRad="); Serial.println(maxDeltaAbortRad, 6);
      disableMotor("max_delta_abort_during_speed_test");
      return;
    }

    if (forceSensorEnabled && forcePeakN > forcePeakAbortN) {
      Serial.print("SPEED_ABORT,reason=force_peak_abort,tMs=");
      Serial.print(elapsedMs);
      Serial.print(",forcePeakN="); Serial.print(forcePeakN, 4);
      Serial.print(",forcePeakAbortN="); Serial.println(forcePeakAbortN, 4);
      disableMotor("force_peak_abort_during_speed_test");
      return;
    }

    if (readNft() == LOW) {
      faultLatched = true;
      Serial.print("SPEED_FAULT,tMs=");
      Serial.println(elapsedMs);
      disableMotor("nFT_low_during_speed_test");
      return;
    }

    if (elapsedMs - lastLogMs >= LOG_PERIOD_MS || elapsedMs == 0 || elapsedMs >= durationMs) {
      lastLogMs = elapsedMs;
      Serial.print("SPEED_LOG,");
      Serial.print(elapsedMs); Serial.print(",");
      Serial.print(readNft()); Serial.print(",");
      Serial.print(direction, 0); Serial.print(",");
      Serial.print(durationS, 3); Serial.print(",");
      Serial.print(effortV, 3); Serial.print(",");
      Serial.print(qCmd, 4); Serial.print(",");
      Serial.print(startAngle, 6); Serial.print(",");
      Serial.print(angle, 6); Serial.print(",");
      Serial.print(delta, 6); Serial.print(",");
      Serial.print(rawVelocity, 6); Serial.print(",");
      Serial.print(filteredVelocity, 6); Serial.print(",");
      Serial.println(avgVelocity, 6);
    }
  }

  motor.move(0.0f);
  delay(50);
  motor.loopFOC();
  motor.move(0.0f);

  float endAngle = readAngle();
  float delta = endAngle - startAngle;
  float avgVelocity = delta / durationS;

  Serial.print("SPEED_RESULT,direction=");
  Serial.print(direction, 0);
  Serial.print(",durationS=");
  Serial.print(durationS, 3);
  Serial.print(",effortV=");
  Serial.print(effortV, 3);
  Serial.print(",qCmdV=");
  Serial.print(qCmd, 4);
  Serial.print(",startAngleRad=");
  Serial.print(startAngle, 6);
  Serial.print(",endAngleRad=");
  Serial.print(endAngle, 6);
  Serial.print(",deltaRad=");
  Serial.print(delta, 6);
  Serial.print(",avgVelocityRadS=");
  Serial.print(avgVelocity, 6);
  Serial.print(",maxAbsVelocityRadS=");
  Serial.print(maxAbsVelocity, 6);
  Serial.print(",maxAbsDeltaRad=");
  Serial.print(maxAbsDelta, 6);
  Serial.print(",maxAbsQVolt=");
  Serial.print(maxAbsQ, 4);
  Serial.print(",maxDeltaAbortRad="); Serial.print(maxDeltaAbortRad, 6);
  Serial.print(",forceEnabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",forceStartN="); Serial.print(forceStartN, 4);
  Serial.print(",forcePeakN="); Serial.print(forcePeakN, 4);
  Serial.print(",forceFinalN="); Serial.print(forceFinalN, 4);
  Serial.print(",forcePeakAbortN="); Serial.print(forcePeakAbortN, 4);
  Serial.print(",nFT=");
  Serial.println(readNft());

  disableMotor("speed_test_complete");
}

void runTimedMove(float deltaRad, float durationS, float requestedEffortLimitV) {
  if (!focReady) {
    Serial.println("MOVE_ABORT,reason=foc_not_ready");
    return;
  }

  if (faultLatched || readNft() == LOW) {
    Serial.println("MOVE_ABORT,reason=fault_before_move");
    return;
  }

  if (fabs(deltaRad) < 1e-6f || fabs(deltaRad) > MAX_ABS_DELTA_RAD) {
    Serial.println("MOVE_ABORT,reason=bad_delta_rad");
    return;
  }

  durationS = clampFloat(durationS, MIN_DURATION_S, MAX_DURATION_S);
  applyEffortLimit(requestedEffortLimitV);
  resetControllers();

  const unsigned long durationMs = (unsigned long)(durationS * 1000.0f);
  const float avgVelocity = deltaRad / durationS;
  const float maxDesiredVelocity = 2.0f * fabs(avgVelocity);
  const float direction = signFloat(deltaRad);
  const float absDelta = fabs(deltaRad);

  float startAngle = readAngle();
  float finalTarget = startAngle + deltaRad;
  float previousAngle = startAngle;
  float previousQ = 0.0f;
  float filteredVelocity = 0.0f;

  float maxAbsPosError = 0.0f;
  float maxAbsVelError = 0.0f;
  float maxAbsQ = 0.0f;
  float forceStartN = readForceN();
  float forcePeakN = forceStartN;
  float forceFinalN = forceStartN;
  float sumSqPosError = 0.0f;
  uint32_t samples = 0;
  unsigned long saturationStartMs = 0;

  Serial.print("MOVE_BEGIN,cmdDeltaRad="); Serial.print(deltaRad, 6);
  Serial.print(",durationS="); Serial.print(durationS, 3);
  Serial.print(",effortLimitV="); Serial.print(effortLimitV, 3);
  Serial.print(",startAngleRad="); Serial.print(startAngle, 6);
  Serial.print(",targetFinalRad="); Serial.print(finalTarget, 6);
  Serial.print(",profile=raised_cosine_velocity");
  Serial.print(",avgVelocityRadS="); Serial.print(avgVelocity, 6);
  Serial.print(",maxDesiredVelocityRadS="); Serial.print(maxDesiredVelocity, 6);
  Serial.print(",controlSign="); Serial.print(controlSign);
  Serial.print(",kpPos="); Serial.print(positionPid.kp(), 4);
  Serial.print(",kiPos="); Serial.print(positionPid.ki(), 4);
  Serial.print(",kdPos="); Serial.print(positionPid.kd(), 4);
  Serial.print(",kpVel="); Serial.print(velocityPid.kp(), 4);
  Serial.print(",kiVel="); Serial.print(velocityPid.ki(), 4);
  Serial.print(",kdVel="); Serial.print(velocityPid.kd(), 4);
  Serial.print(",pidPosOutLimitV="); Serial.print(positionPid.outputLimit(), 4);
  Serial.print(",pidVelOutLimitV="); Serial.print(velocityPid.outputLimit(), 4);
  Serial.print(",ffV="); Serial.print(feedforwardV, 4);
  Serial.print(",driveFloorV="); Serial.print(driveFloorV, 4);
  Serial.print(",qSlewRateVPerS="); Serial.print(qSlewRateVPerS, 4);
  Serial.print(",forceStartN="); Serial.println(forceStartN, 4);

  printMotionHeader();

  motor.enable();
  digitalWrite(PIN_EN, HIGH);

  unsigned long t0Ms = millis();
  unsigned long lastLogMs = 0;
  unsigned long lastControlUs = micros();

  while (millis() - t0Ms <= durationMs) {
    if (hostStopRequestedDuringMotion()) {
      abortMove("host_stop", millis() - t0Ms);
      return;
    }

    unsigned long nowUs = micros();
    float dt = (float)(nowUs - lastControlUs) * 1e-6f;

    if (dt < (float)CONTROL_PERIOD_US * 1e-6f) {
      motor.loopFOC();
      continue;
    }

    lastControlUs = nowUs;
    dt = clampFloat(dt, 0.0001f, 0.02f);

    unsigned long elapsedMs = millis() - t0Ms;
    float u = clampFloat((float)elapsedMs / (float)durationMs, 0.0f, 1.0f);
    float posProfile = raisedCosinePosition(u);
    float velScale = raisedCosineVelocityScale(u);

    float desiredAngle = startAngle + deltaRad * posProfile;
    float desiredVelocity = avgVelocity * velScale;

    updateSensor();

    float angle = sensor.getAngle();
    float rawVelocity = (angle - previousAngle) / dt;
    previousAngle = angle;

    float alpha = dt / (velocityFilterTauS + dt);
    filteredVelocity += alpha * (rawVelocity - filteredVelocity);

    float measuredDelta = angle - startAngle;
    float posError = desiredAngle - angle;
    float velocityError = desiredVelocity - filteredVelocity;
    float signedProgress = direction * measuredDelta;
    float signedRemaining = direction * (finalTarget - angle);
    float progressPct = 100.0f * measuredDelta / deltaRad;

    bool movingPart = velScale > 0.05f;
    float floorActivationError = positionPid.deadband();
    if (floorActivationError < 0.03f) floorActivationError = 0.03f;
    float correctionDir = posError >= 0.0f ? 1.0f : -1.0f;
    bool stillApproachingTarget = signedRemaining > floorActivationError;
    // Feedforward/floor are disabled near target and after overshoot. Drive floor follows
    // correction direction, not just the planned trajectory direction.
    float driveFloorCmd = (movingPart && stillApproachingTarget && fabs(posError) > floorActivationError)
                            ? driveFloorV * correctionDir
                            : 0.0f;
    float ffCmd = (movingPart && stillApproachingTarget)
                    ? feedforwardV * direction * clampFloat(velScale / 2.0f, 0.0f, 1.0f)
                    : 0.0f;
    float posCmd = positionPid.update(posError, dt);
    float velCmd = velocityPid.update(velocityError, dt);

    float logicalCmdV = driveFloorCmd + ffCmd + posCmd + velCmd;
    float qUnsat = (float)controlSign * logicalCmdV;
    float qLimited = clampFloat(qUnsat, -effortLimitV, effortLimitV);
    float qCmd = applySlewLimit(qLimited, previousQ, dt);
    previousQ = qCmd;

    motor.loopFOC();
    motor.move(qCmd);

    if (readNft() == LOW) {
      faultLatched = true;
      Serial.print("MOVE_FAULT,tMs=");
      Serial.println(elapsedMs);
      disableMotor("nFT_low_during_move");
      return;
    }

    if (elapsedMs > 250 && signedProgress < -wrongDirectionAbortRad) {
      abortMove("wrong_direction", elapsedMs);
      return;
    }

    if (signedProgress > absDelta + overshootAbortRad) {
      abortMove("overshoot", elapsedMs);
      return;
    }

    float adaptiveTrackingAbortRad = max(trackingAbortRad, 0.75f * absDelta);
    if (fabs(posError) > adaptiveTrackingAbortRad) {
      abortMove("tracking_error_runaway", elapsedMs);
      return;
    }

    bool saturated = fabs(qCmd) >= saturationRatio * effortLimitV;
    bool stillLagging = signedRemaining > 0.25f * absDelta;
    if (saturated && stillLagging) {
      if (saturationStartMs == 0) saturationStartMs = elapsedMs;
      if (elapsedMs - saturationStartMs > saturationAbortMs) {
        abortMove("saturation_timeout", elapsedMs);
        return;
      }
    } else {
      saturationStartMs = 0;
    }

    float absPosError = fabs(posError);
    float absVelError = fabs(velocityError);
    float absQ = fabs(qCmd);

    if (absPosError > maxAbsPosError) maxAbsPosError = absPosError;
    if (absVelError > maxAbsVelError) maxAbsVelError = absVelError;
    if (absQ > maxAbsQ) maxAbsQ = absQ;
    float forceNow = readForceN();
    if (forceNow > forcePeakN) forcePeakN = forceNow;
    forceFinalN = forceNow;
    if (forceSensorEnabled && forcePeakN > forcePeakAbortN) {
      abortMove("force_peak_abort", elapsedMs);
      return;
    }
    sumSqPosError += posError * posError;
    samples++;

    if (elapsedMs - lastLogMs >= LOG_PERIOD_MS || elapsedMs == 0 || elapsedMs >= durationMs) {
      lastLogMs = elapsedMs;
      logMotionRow(elapsedMs, deltaRad, durationS, startAngle, finalTarget,
                   u, posProfile, velScale, desiredAngle, angle, measuredDelta,
                   posError, desiredVelocity, filteredVelocity, velocityError,
                   driveFloorCmd, ffCmd, posCmd, velCmd, qUnsat, qCmd, progressPct);
    }
  }

  motor.move(0.0f);
  delay(50);
  motor.loopFOC();
  motor.move(0.0f);

  float endAngle = readAngle();
  float achievedDelta = endAngle - startAngle;
  float achievedPct = 100.0f * achievedDelta / deltaRad;
  float finalError = finalTarget - endAngle;
  float rmsPosError = samples > 0 ? sqrt(sumSqPosError / (float)samples) : NAN;

  Serial.print("MOVE_RESULT,cmdDeltaRad="); Serial.print(deltaRad, 6);
  Serial.print(",durationS="); Serial.print(durationS, 3);
  Serial.print(",effortLimitV="); Serial.print(effortLimitV, 3);
  Serial.print(",startAngleRad="); Serial.print(startAngle, 6);
  Serial.print(",endAngleRad="); Serial.print(endAngle, 6);
  Serial.print(",achievedDeltaRad="); Serial.print(achievedDelta, 6);
  Serial.print(",achievedPct="); Serial.print(achievedPct, 2);
  Serial.print(",finalErrorRad="); Serial.print(finalError, 6);
  Serial.print(",rmsPosErrorRad="); Serial.print(rmsPosError, 6);
  Serial.print(",maxAbsPosErrorRad="); Serial.print(maxAbsPosError, 6);
  Serial.print(",maxAbsVelErrorRadS="); Serial.print(maxAbsVelError, 6);
  Serial.print(",maxAbsQVolt="); Serial.print(maxAbsQ, 4);
  Serial.print(",forceEnabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",forceStartN="); Serial.print(forceStartN, 4);
  Serial.print(",forcePeakN="); Serial.print(forcePeakN, 4);
  Serial.print(",forceFinalN="); Serial.print(forceFinalN, 4);
  Serial.print(",forcePeakAbortN="); Serial.print(forcePeakAbortN, 4);
  Serial.print(",nFT="); Serial.println(readNft());

  disableMotor("move_complete");
}

String payloadAfterCommand(String line) {
  if (line.length() <= 1) return "";
  String payload = line.substring(1);
  payload.trim();
  if (payload.startsWith("=")) {
    payload.remove(0, 1);
    payload.trim();
  }
  return payload;
}

String payloadAfterToken(String line, const char* token) {
  String payload = line;
  payload.trim();
  int tokenLen = strlen(token);
  if (payload.length() <= tokenLen) return "";
  payload = payload.substring(tokenLen);
  payload.trim();
  if (payload.startsWith("=")) {
    payload.remove(0, 1);
    payload.trim();
  }
  return payload;
}

bool startsWithIgnoreCase(String line, const char* token) {
  String lhs = line;
  lhs.trim();
  String rhs = String(token);
  lhs.toUpperCase();
  rhs.toUpperCase();
  return lhs.startsWith(rhs);
}

bool parseFloatList(String payload, float* values, int expectedCount) {
  payload.trim();
  if (payload.length() == 0) return false;

  for (int i = 0; i < expectedCount; i++) {
    payload.trim();
    if (payload.length() == 0) return false;

    int sep = payload.indexOf(' ');
    int tab = payload.indexOf('\t');
    if (tab >= 0 && (sep < 0 || tab < sep)) sep = tab;

    String token;
    if (i == expectedCount - 1) {
      token = payload;
      payload = "";
    } else {
      if (sep < 0) return false;
      token = payload.substring(0, sep);
      payload = payload.substring(sep + 1);
    }

    token.trim();
    if (token.length() == 0) return false;
    values[i] = token.toFloat();
  }
  return true;
}


void runPulseBreakaway(float directionInput, float pulseMsInput, float requestedQV, float settleMsInput, float repeatsInput) {
  if (!focReady) {
    Serial.println("PULSE_ABORT,reason=foc_not_ready");
    return;
  }

  if (faultLatched || readNft() == LOW) {
    Serial.println("PULSE_ABORT,reason=fault_before_pulse");
    return;
  }

  float direction = signFloat(directionInput);
  if (direction == 0.0f) {
    Serial.println("PULSE_ABORT,reason=bad_direction,use=PB <1|-1> <pulse_ms> <q_v> <settle_ms> <repeats>");
    return;
  }

  unsigned long pulseMs = (unsigned long)clampFloat(pulseMsInput, 1.0f, 100.0f);
  float requestedQVRaw = fabs(requestedQV);
  float qV = clampFloat(requestedQVRaw, PULSE_MIN_Q_V, PULSE_MAX_Q_V);
  bool pulseClampActive = fabs(requestedQVRaw - qV) > 0.0005f;
  unsigned long settleMs = (unsigned long)clampFloat(settleMsInput, 0.0f, 5000.0f);
  int repeats = (int)clampFloat(repeatsInput, 1.0f, 50.0f);
  float qCmd = (float)controlSign * direction * qV;
  unsigned long pulseUs = pulseMs * 1000UL;
  unsigned long neutralizeUs = PULSE_NEUTRALIZE_MS * 1000UL;
  unsigned long testId = millis();

  Serial.print("PULSE_BEGIN,test_id="); Serial.print(testId);
  Serial.print(",direction="); Serial.print(direction, 0);
  Serial.print(",pulse_ms="); Serial.print(pulseMs);
  Serial.print(",requested_q_v="); Serial.print(requestedQVRaw, 4);
  Serial.print(",requested_q_v_raw="); Serial.print(requestedQVRaw, 4);
  Serial.print(",requested_q_v_limited="); Serial.print(qV, 4);
  Serial.print(",pulse_max_q_v="); Serial.print(PULSE_MAX_Q_V, 4);
  Serial.print(",clamp_active="); Serial.print(pulseClampActive ? 1 : 0);
  Serial.print(",applied_q_v="); Serial.print(qCmd, 4);
  Serial.print(",control_sign="); Serial.print(controlSign);
  Serial.print(",settle_ms="); Serial.print(settleMs);
  Serial.print(",repeats="); Serial.println(repeats);

  for (int i = 1; i <= repeats; i++) {
    if (faultLatched || readNft() == LOW) {
      faultLatched = true;
      Serial.print("PULSE_ABORT,test_id="); Serial.print(testId);
      Serial.print(",repeat_index="); Serial.print(i);
      Serial.println(",reason=fault_before_repeat");
      disableMotor("fault_before_pulse_repeat");
      return;
    }

    float startAngle = readAngle();
    float forceStartN = readForceN();
    float forcePeakN = forceStartN;
    float forceFinalN = forceStartN;
    motor.enable();
    digitalWrite(PIN_EN, HIGH);

    bool forceAbort = false;
    unsigned long t0 = micros();
    while ((micros() - t0) < pulseUs) {
      if (hostStopRequestedDuringMotion()) {
        Serial.print("PULSE_ABORT,test_id="); Serial.print(testId);
        Serial.print(",repeat_index="); Serial.print(i);
        Serial.println(",reason=host_stop");
        disableMotor("host_stop_during_pulse");
        return;
      }
      motor.loopFOC();
      motor.move(qCmd);
      float forceNow = readForceN();
      if (forceNow > forcePeakN) forcePeakN = forceNow;
      forceFinalN = forceNow;
      if (forceSensorEnabled && forcePeakN > forcePeakAbortN) {
        forceAbort = true;
        break;
      }
      if (readNft() == LOW) {
        faultLatched = true;
        break;
      }
    }

    // Actively command neutral q for a short period, then disable outputs.
    unsigned long tn = micros();
    while ((micros() - tn) < neutralizeUs) {
      motor.loopFOC();
      motor.move(0.0f);
    }
    disableMotor("pulse_repeat_complete");

    if (settleMs > 0) {
      delay(settleMs);
    }

    float finalAngle = readAngle();
    float delta = finalAngle - startAngle;
    float absDelta = fabs(delta);
    bool motionDetected = absDelta >= PULSE_MOTION_THRESHOLD_RAD;
    bool directionCorrect = motionDetected && ((direction > 0.0f && delta > 0.0f) || (direction < 0.0f && delta < 0.0f));
    // In no-force-sensor mode, pulse delta is a measurement, not an abort criterion.
    // With force sensor enabled, keep the delta guard as an additional bench protection.
    bool excessiveJump = forceSensorEnabled && (absDelta > PULSE_MAX_ABS_DELTA_RAD);
    bool faultNow = faultLatched || (readNft() == LOW);
    bool forcePeakAbort = forceAbort || (forceSensorEnabled && forcePeakN > forcePeakAbortN);
    if (faultNow) {
      faultLatched = true;
    }
    const char* verdict = "controlled_step";
    if (faultNow) {
      verdict = "fault";
    } else if (forcePeakAbort) {
      verdict = "force_peak_abort";
    } else if (excessiveJump) {
      verdict = "excessive_jump";
    } else if (!motionDetected) {
      verdict = "no_motion";
    } else if (!directionCorrect) {
      verdict = "wrong_direction";
    }

    Serial.print("PULSE_RESULT,test_id="); Serial.print(testId);
    Serial.print(",repeat_index="); Serial.print(i);
    Serial.print(",direction="); Serial.print(direction, 0);
    Serial.print(",pulse_ms="); Serial.print(pulseMs);
    Serial.print(",requested_q_v="); Serial.print(requestedQVRaw, 4);
    Serial.print(",requested_q_v_raw="); Serial.print(requestedQVRaw, 4);
    Serial.print(",requested_q_v_limited="); Serial.print(qV, 4);
    Serial.print(",pulse_max_q_v="); Serial.print(PULSE_MAX_Q_V, 4);
    Serial.print(",clamp_active="); Serial.print(pulseClampActive ? 1 : 0);
    Serial.print(",applied_q_v="); Serial.print(qCmd, 4);
    Serial.print(",control_sign="); Serial.print(controlSign);
    Serial.print(",start_angle_rad="); Serial.print(startAngle, 6);
    Serial.print(",final_angle_rad="); Serial.print(finalAngle, 6);
    Serial.print(",delta_rad="); Serial.print(delta, 6);
    Serial.print(",abs_delta_rad="); Serial.print(absDelta, 6);
    Serial.print(",motion_detected="); Serial.print(motionDetected ? 1 : 0);
    Serial.print(",direction_correct="); Serial.print(directionCorrect ? 1 : 0);
    Serial.print(",excessive_jump="); Serial.print(excessiveJump ? 1 : 0);
    Serial.print(",delta_guard_active="); Serial.print(forceSensorEnabled ? 1 : 0);
    Serial.print(",forceEnabled="); Serial.print(forceSensorEnabled ? 1 : 0);
    Serial.print(",forceStartN="); Serial.print(forceStartN, 4);
    Serial.print(",forcePeakN="); Serial.print(forcePeakN, 4);
    Serial.print(",forceFinalN="); Serial.print(forceFinalN, 4);
    Serial.print(",forcePeakAbortN="); Serial.print(forcePeakAbortN, 4);
    Serial.print(",forcePeakAbort="); Serial.print(forcePeakAbort ? 1 : 0);
    Serial.print(",nFT="); Serial.print(readNft());
    Serial.print(",fault_latched="); Serial.print(faultLatched ? 1 : 0);
    Serial.print(",verdict="); Serial.println(verdict);

    if (faultNow) {
      Serial.print("PULSE_ABORT,test_id="); Serial.print(testId);
      Serial.print(",repeat_index="); Serial.print(i);
      Serial.println(",reason=fault");
      return;
    }
    if (forcePeakAbort) {
      Serial.print("PULSE_ABORT,test_id="); Serial.print(testId);
      Serial.print(",repeat_index="); Serial.print(i);
      Serial.print(",reason=force_peak_abort,forcePeakN="); Serial.println(forcePeakN, 4);
      return;
    }
    if (excessiveJump) {
      Serial.print("PULSE_ABORT,test_id="); Serial.print(testId);
      Serial.print(",repeat_index="); Serial.print(i);
      Serial.println(",reason=excessive_jump");
      return;
    }
  }

  Serial.print("PULSE_DONE,test_id="); Serial.print(testId);
  Serial.print(",direction="); Serial.print(direction, 0);
  Serial.print(",pulse_ms="); Serial.print(pulseMs);
  Serial.print(",requested_q_v="); Serial.print(requestedQVRaw, 4);
  Serial.print(",requested_q_v_raw="); Serial.print(requestedQVRaw, 4);
  Serial.print(",requested_q_v_limited="); Serial.print(qV, 4);
  Serial.print(",pulse_max_q_v="); Serial.print(PULSE_MAX_Q_V, 4);
  Serial.print(",clamp_active="); Serial.print(pulseClampActive ? 1 : 0);
  Serial.print(",repeats="); Serial.println(repeats);
}

void printHelp() {
  Serial.println("HELP_BEGIN");
  Serial.println("Commands:");
  Serial.println("  h                         help");
  Serial.println("  ?                         help");
  Serial.println("  q                         identity/quick ping");
  Serial.println("  p                         status");
  Serial.println("  PB <dir> <pulse_ms> <q_v> <settle_ms> <repeats> direct q-axis voltage pulse characterization");
  Serial.println("  s                         AS5600 sample");
  Serial.println("  U <supplyV>               set driver supply voltage before init, default 24.0 V");
  Serial.println("  i                         clean init FOC torque-voltage mode");
  Serial.println("  M <rad> <sec> <effortV>   smooth velocity-first timed rotation diagnostic");
  Serial.println("  V <dir> <sec> <effortV>   speed characterization, dir is 1 or -1");
  Serial.println("  VA <dir> <sec> <effortV> <max_delta_rad> force-sensor mode only: optional angle abort; no-force mode ignores max_delta");
  Serial.println("  FC <enabled> <zeroRaw> <N_per_raw> <peakAbortN> optional analog force sensor config");
  Serial.println("  FS                        sample optional analog force sensor");
  Serial.println("  G <kpPos> <kpVel>         backward-compatible P-only gains");
  Serial.println("  J <pKp> <pKi> <pKd> <vKp> <vKi> <vKd>  full PID gains");
  Serial.println("  L <pOut> <vOut> <pI> <vI> PID output and integral limits");
  Serial.println("  D <pDeadband> <vDeadband> PID deadbands in rad and rad/s");
  Serial.println("  T <pTau> <vTau>           derivative low-pass tau in seconds");
  Serial.println("  F <ffV> <floorV>          feedforward and drive floor");
  Serial.println("  A <V_per_s>               q-command slew rate");
  Serial.println("  C <1|-1>                  control sign");
  Serial.println("  B                         print one heartbeat/status heartbeat line");
  Serial.println("  B <0|1>                   advanced: continuous heartbeat off/on");
  Serial.println("  0 or !                    stop/disable output");
  Serial.println("  x                         debug-only software reset; not normal workflow");
  Serial.println("HELP_END");
}

void printIdentity() {
  Serial.print("IDENT,firmware=06K_serial_first_gui_ready_controller_v14_9_3,baud=115200,tMs=");
  Serial.println(millis());
}

void processLine(String line) {
  line.trim();
  if (line.length() == 0) return;

  Serial.print("CMD_RX,raw=");
  Serial.println(line);

  String rawLine = line;
  char rawCmd = line.charAt(0);
  char cmd = rawCmd;
  if (cmd >= 'a' && cmd <= 'z') cmd -= 32;

  // Keep plain p/P as status. Use unambiguous PB with arguments for pulse characterization.
  if (rawLine == "p" || rawLine == "P") { printStatus("STATUS"); return; }

  if (startsWithIgnoreCase(rawLine, "PB ") || startsWithIgnoreCase(rawLine, "PB=")) {
    float values[5];
    if (!parseFloatList(payloadAfterToken(line, "PB"), values, 5)) {
      Serial.println("ERR,bad_pulse_command,use=PB <1|-1> <pulse_ms> <q_v> <settle_ms> <repeats>");
      return;
    }
    runPulseBreakaway(values[0], values[1], values[2], values[3], values[4]);
    return;
  }

  if (cmd == 'H' || cmd == '?') { printHelp(); return; }
  if (cmd == 'Q') { printIdentity(); return; }
  if (cmd == 'X') { resetDriverAndState(); return; }
  if (cmd == 'S') { printSensorSample(); return; }
  if (cmd == 'U') {
    String payload = payloadAfterCommand(line);
    if (payload.length() == 0) {
      Serial.println("ERR,bad_supply_command,use=U <supplyV>");
      return;
    }
    setSupplyVoltage(payload.toFloat());
    return;
  }

  if (startsWithIgnoreCase(rawLine, "MC ") || startsWithIgnoreCase(rawLine, "MC=")) {
    float values[3];
    if (!parseFloatList(payloadAfterToken(line, "MC"), values, 3)) {
      Serial.println("ERR,bad_motor_config,use=MC <pole_pairs> <phase_resistance_ohm> <kv_rpm_per_v>");
      return;
    }
    setMotorConfig(values[0], values[1], values[2]);
    return;
  }
  if (cmd == 'I') { initFocClean(); return; }
  if (cmd == '0' || cmd == '!') { disableMotor("manual_stop"); return; }

  if (cmd == 'P') {
    Serial.println("ERR,pulse_command_renamed,use=PB <1|-1> <pulse_ms> <q_v> <settle_ms> <repeats>; plain p/P is status");
    return;
  }


  if (startsWithIgnoreCase(rawLine, "FC ") || startsWithIgnoreCase(rawLine, "FC=")) {
    float values[4];
    if (!parseFloatList(payloadAfterToken(line, "FC"), values, 4)) {
      Serial.println("ERR,bad_force_config,use=FC <enabled> <zeroRaw> <N_per_raw> <peakAbortN>");
      return;
    }
    setForceConfig(values[0], values[1], values[2], values[3]);
    return;
  }

  if (rawLine == "FS" || rawLine == "fs") {
    printForceSample();
    return;
  }

  if (startsWithIgnoreCase(rawLine, "VA ") || startsWithIgnoreCase(rawLine, "VA=")) {
    float values[4];
    if (!parseFloatList(payloadAfterToken(line, "VA"), values, 4)) {
      Serial.println("ERR,bad_bounded_speed_command,use=VA <1|-1> <sec> <effortV> <max_delta_rad>");
      return;
    }
    runSpeedCharacterization(values[0], values[1], values[2], values[3]);
    return;
  }

  if (cmd == 'V') {
    float values[3];
    if (!parseFloatList(payloadAfterCommand(line), values, 3)) {
      Serial.println("ERR,bad_speed_command,use=V <1|-1> <sec> <effortV>");
      return;
    }
    runSpeedCharacterization(values[0], values[1], values[2]);
    return;
  }

  if (cmd == 'M') {
    float values[3];
    if (!parseFloatList(payloadAfterCommand(line), values, 3)) {
      Serial.println("ERR,bad_move_command,use=M <rad> <sec> <effortV>");
      return;
    }
    runTimedMove(values[0], values[1], values[2]);
    return;
  }

  if (cmd == 'G') {
    float values[2];
    if (!parseFloatList(payloadAfterCommand(line), values, 2)) {
      Serial.println("ERR,bad_gains_command,use=G <kpPos> <kpVel>");
      return;
    }
    positionPid.setKp(clampFloat(values[0], 0.0f, 3.0f));
    velocityPid.setKp(clampFloat(values[1], 0.0f, 2.0f));
    Serial.print("GAINS_SET,kpPos="); Serial.print(positionPid.kp(), 4);
    Serial.print(",kpVel="); Serial.println(velocityPid.kp(), 4);
    return;
  }

  if (cmd == 'J') {
    float values[6];
    if (!parseFloatList(payloadAfterCommand(line), values, 6)) {
      Serial.println("ERR,bad_pid_gains_command,use=J <pKp> <pKi> <pKd> <vKp> <vKi> <vKd>");
      return;
    }
    positionPid.setGains(clampFloat(values[0], 0.0f, 3.0f),
                         clampFloat(values[1], 0.0f, 3.0f),
                         clampFloat(values[2], 0.0f, 3.0f));
    velocityPid.setGains(clampFloat(values[3], 0.0f, 2.0f),
                         clampFloat(values[4], 0.0f, 2.0f),
                         clampFloat(values[5], 0.0f, 2.0f));
    Serial.print("PID_GAINS_SET,kpPos="); Serial.print(positionPid.kp(), 4);
    Serial.print(",kiPos="); Serial.print(positionPid.ki(), 4);
    Serial.print(",kdPos="); Serial.print(positionPid.kd(), 4);
    Serial.print(",kpVel="); Serial.print(velocityPid.kp(), 4);
    Serial.print(",kiVel="); Serial.print(velocityPid.ki(), 4);
    Serial.print(",kdVel="); Serial.println(velocityPid.kd(), 4);
    return;
  }

  if (cmd == 'L') {
    float values[4];
    if (!parseFloatList(payloadAfterCommand(line), values, 4)) {
      Serial.println("ERR,bad_pid_limits_command,use=L <pOut> <vOut> <pI> <vI>");
      return;
    }
    positionPid.setLimits(clampFloat(values[0], 0.0f, MAX_EFFORT_LIMIT_V),
                          clampFloat(values[2], 0.0f, 50.0f));
    velocityPid.setLimits(clampFloat(values[1], 0.0f, MAX_EFFORT_LIMIT_V),
                          clampFloat(values[3], 0.0f, 50.0f));
    Serial.print("PID_LIMITS_SET,posOutV="); Serial.print(positionPid.outputLimit(), 4);
    Serial.print(",velOutV="); Serial.print(velocityPid.outputLimit(), 4);
    Serial.print(",posIntegralLimit="); Serial.print(positionPid.integralLimit(), 4);
    Serial.print(",velIntegralLimit="); Serial.println(velocityPid.integralLimit(), 4);
    return;
  }

  if (cmd == 'D') {
    float values[2];
    if (!parseFloatList(payloadAfterCommand(line), values, 2)) {
      Serial.println("ERR,bad_pid_deadband_command,use=D <posDeadbandRad> <velDeadbandRadS>");
      return;
    }
    positionPid.setDeadband(clampFloat(values[0], 0.0f, 2.0f));
    velocityPid.setDeadband(clampFloat(values[1], 0.0f, 5.0f));
    Serial.print("PID_DEADBAND_SET,posDeadbandRad="); Serial.print(positionPid.deadband(), 4);
    Serial.print(",velDeadbandRadS="); Serial.println(velocityPid.deadband(), 4);
    return;
  }

  if (cmd == 'T') {
    float values[2];
    if (!parseFloatList(payloadAfterCommand(line), values, 2)) {
      Serial.println("ERR,bad_pid_tau_command,use=T <posDerivativeTauS> <velDerivativeTauS>");
      return;
    }
    positionPid.setDerivativeTau(clampFloat(values[0], 0.0f, 1.0f));
    velocityPid.setDerivativeTau(clampFloat(values[1], 0.0f, 1.0f));
    Serial.print("PID_TAU_SET,posDerivativeTauS="); Serial.print(positionPid.derivativeTauS(), 4);
    Serial.print(",velDerivativeTauS="); Serial.println(velocityPid.derivativeTauS(), 4);
    return;
  }

  if (cmd == 'F') {
    float values[2];
    if (!parseFloatList(payloadAfterCommand(line), values, 2)) {
      Serial.println("ERR,bad_feedforward_command,use=F <ffV> <floorV>");
      return;
    }
    feedforwardV = clampFloat(values[0], 0.0f, 2.0f);
    driveFloorV = clampFloat(values[1], 0.0f, 2.0f);
    Serial.print("FEEDFORWARD_SET,ffV="); Serial.print(feedforwardV, 4);
    Serial.print(",driveFloorV="); Serial.println(driveFloorV, 4);
    return;
  }

  if (cmd == 'A') {
    String payload = payloadAfterCommand(line);
    if (payload.length() == 0) {
      Serial.println("ERR,bad_slew_command,use=A <V_per_s>");
      return;
    }
    qSlewRateVPerS = clampFloat(payload.toFloat(), 0.1f, 30.0f);
    Serial.print("SLEW_SET,qSlewRateVPerS="); Serial.println(qSlewRateVPerS, 4);
    return;
  }

  if (cmd == 'C') {
    String payload = payloadAfterCommand(line);
    int s = payload.toInt();
    if (s == 1 || s == -1) {
      controlSign = s;
      Serial.print("CONTROL_SIGN_SET,controlSign="); Serial.println(controlSign);
    } else {
      Serial.println("ERR,bad_control_sign,use=C <1|-1>");
    }
    return;
  }

  if (cmd == 'B') {
    String payload = payloadAfterCommand(line);
    payload.trim();

    if (payload.length() == 0) {
      printHeartbeatLine();
      return;
    }

    int b = payload.toInt();
    heartbeatEnabled = (b != 0);
    Serial.print("HEARTBEAT_SET,enabled="); Serial.println(heartbeatEnabled);
    if (heartbeatEnabled) {
      printHeartbeatLine();
    }
    return;
  }

  Serial.println("ERR,unknown_command");
}

void readSerialLines() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      processLine(inputLine);
      inputLine = "";
      continue;
    }
    inputLine += c;
    if (inputLine.length() > 140) {
      inputLine = "";
      Serial.println("ERR,line_too_long");
    }
  }
}

void printHeartbeatLine() {
  unsigned long now = millis();
  Serial.print("HB,tMs="); Serial.print(now);
  Serial.print(",nFT="); Serial.print(readNft());
  Serial.print(",EN="); Serial.print(digitalRead(PIN_EN));
  Serial.print(",sensorReady="); Serial.print(sensorReady);
  Serial.print(",driverReady="); Serial.print(driverReady);
  Serial.print(",motorReady="); Serial.print(motorReady);
  Serial.print(",focReady="); Serial.print(focReady);
  Serial.print(",faultLatched="); Serial.print(faultLatched);
  Serial.print(",supplyV="); Serial.print(supplyVoltageV, 2);
  Serial.print(",motorPolePairs="); Serial.print(motorPolePairs);
  Serial.print(",motorPhaseResistanceOhm="); Serial.print(motorPhaseResistanceOhm, 4);
  Serial.print(",motorKvRpmPerV="); Serial.print(motorKvRpmPerVolt, 4);
  Serial.print(",forceEnabled="); Serial.print(forceSensorEnabled ? 1 : 0);
  Serial.print(",forceN="); Serial.println(readForceN(), 4);
}

void maybePrintHeartbeat() {
  unsigned long now = millis();
  const bool inStartupWindow = ENABLE_STARTUP_HEARTBEAT && (now <= STARTUP_HEARTBEAT_WINDOW_MS);
  const bool allowed = heartbeatEnabled || inStartupWindow;

  if (!allowed) return;
  if (now - lastHeartbeatMs < HEARTBEAT_PERIOD_MS) return;
  lastHeartbeatMs = now;
  printHeartbeatLine();
}

void printSerialAlive(const char* stage) {
  Serial.print("SERIAL_ALIVE,firmware=06K_serial_first_gui_ready_controller,stage=");
  Serial.print(stage);
  Serial.print(",tMs=");
  Serial.println(millis());
}

void setup() {
  Serial.begin(115200);

  // Serial-first boot proof. These lines are printed before SimpleFOC init,
  // sensor init, driver init, or any motor action. If Arduino Serial Monitor
  // does not show these lines at 115200 baud, the issue is upload/port/USB,
  // not motor control or GUI parsing.
  delay(300);
  for (int i = 0; i < 8; i++) {
    printSerialAlive("setup_enter");
    delay(250);
  }

  pinMode(PIN_PWM_A, OUTPUT);
  pinMode(PIN_PWM_B, OUTPUT);
  pinMode(PIN_PWM_C, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_NFT, INPUT_PULLUP);
  pinMode(PIN_NRT, OUTPUT);
  pinMode(PIN_FORCE, INPUT);
  printSerialAlive("pins_configured");

  digitalWrite(PIN_NRT, HIGH);
  forceOutputsOff();
  printSerialAlive("outputs_forced_off");

  configureControllerDefaults();
  printSerialAlive("controller_defaults_configured");

  Serial.println("GUI_READY,firmware=06K_serial_first_gui_ready_controller_v14_9_3,baud=115200,lineEnding=LF");
  printIdentity();
  printHelp();
  printStatus("BOOT");
}

void loop() {
  if (readNft() == LOW && !faultLatched) {
    faultLatched = true;
    disableMotor("nFT_low_async");
    printStatus("FAULT_STATUS");
  }
  readSerialLines();
  maybePrintHeartbeat();
}
