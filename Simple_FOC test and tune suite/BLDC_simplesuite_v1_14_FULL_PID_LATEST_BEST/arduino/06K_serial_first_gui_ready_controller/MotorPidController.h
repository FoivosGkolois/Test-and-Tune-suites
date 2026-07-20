#ifndef MOTOR_PID_CONTROLLER_H
#define MOTOR_PID_CONTROLLER_H

#include <math.h>

struct MotorPidConfig {
  float kp;
  float ki;
  float kd;
  float outputLimit;
  float integralLimit;
  float derivativeTauS;
  float deadband;
};

struct MotorPidSnapshot {
  float error;
  float pTerm;
  float iTerm;
  float dTerm;
  float output;
};

class MotorPidController {
public:
  MotorPidController()
    : config_{0.0f, 0.0f, 0.0f, 4.0f, 0.0f, 0.0f, 0.0f},
      integral_(0.0f),
      previousError_(0.0f),
      filteredDerivative_(0.0f),
      hasPreviousError_(false),
      snapshot_{0.0f, 0.0f, 0.0f, 0.0f, 0.0f} {}

  void configure(const MotorPidConfig& config) {
    config_ = sanitizeConfig(config);
    reset();
  }

  void setGains(float kp, float ki, float kd) {
    config_.kp = nonNegative(kp);
    config_.ki = nonNegative(ki);
    config_.kd = nonNegative(kd);
    reset();
  }

  void setKp(float kp) {
    config_.kp = nonNegative(kp);
  }

  void setLimits(float outputLimit, float integralLimit) {
    config_.outputLimit = nonNegative(outputLimit);
    config_.integralLimit = nonNegative(integralLimit);
    integral_ = clampSymmetric(integral_, config_.integralLimit);
  }

  void setDeadband(float deadband) {
    config_.deadband = nonNegative(deadband);
  }

  void setDerivativeTau(float derivativeTauS) {
    config_.derivativeTauS = nonNegative(derivativeTauS);
    filteredDerivative_ = 0.0f;
    hasPreviousError_ = false;
  }

  void reset() {
    integral_ = 0.0f;
    previousError_ = 0.0f;
    filteredDerivative_ = 0.0f;
    hasPreviousError_ = false;
    snapshot_ = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  }

  float update(float error, float dtS) {
    dtS = clamp(dtS, 0.0001f, 0.1f);

    float effectiveError = applyDeadband(error);
    float pTerm = config_.kp * effectiveError;

    if (config_.ki > 0.0f && config_.integralLimit > 0.0f) {
      integral_ += effectiveError * dtS;
      integral_ = clampSymmetric(integral_, config_.integralLimit);
    } else {
      integral_ = 0.0f;
    }
    float iTerm = config_.ki * integral_;

    float derivative = 0.0f;
    if (hasPreviousError_) {
      derivative = (effectiveError - previousError_) / dtS;
    }
    previousError_ = effectiveError;
    hasPreviousError_ = true;

    if (config_.derivativeTauS > 0.0f) {
      float alpha = dtS / (config_.derivativeTauS + dtS);
      filteredDerivative_ += alpha * (derivative - filteredDerivative_);
    } else {
      filteredDerivative_ = derivative;
    }
    float dTerm = config_.kd * filteredDerivative_;

    float output = pTerm + iTerm + dTerm;
    output = clampSymmetric(output, config_.outputLimit);

    snapshot_ = {effectiveError, pTerm, iTerm, dTerm, output};
    return output;
  }

  const MotorPidConfig& config() const { return config_; }
  const MotorPidSnapshot& snapshot() const { return snapshot_; }

  float kp() const { return config_.kp; }
  float ki() const { return config_.ki; }
  float kd() const { return config_.kd; }
  float outputLimit() const { return config_.outputLimit; }
  float integralLimit() const { return config_.integralLimit; }
  float derivativeTauS() const { return config_.derivativeTauS; }
  float deadband() const { return config_.deadband; }

private:
  MotorPidConfig config_;
  float integral_;
  float previousError_;
  float filteredDerivative_;
  bool hasPreviousError_;
  MotorPidSnapshot snapshot_;

  static float nonNegative(float value) {
    return value < 0.0f ? 0.0f : value;
  }

  static float clamp(float value, float lo, float hi) {
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
  }

  static float clampSymmetric(float value, float limit) {
    if (limit <= 0.0f) return value;
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
  }

  float applyDeadband(float error) const {
    if (config_.deadband <= 0.0f) return error;
    if (fabs(error) <= config_.deadband) return 0.0f;
    return error > 0.0f ? error - config_.deadband : error + config_.deadband;
  }

  static MotorPidConfig sanitizeConfig(const MotorPidConfig& input) {
    MotorPidConfig output = input;
    output.kp = nonNegative(output.kp);
    output.ki = nonNegative(output.ki);
    output.kd = nonNegative(output.kd);
    output.outputLimit = nonNegative(output.outputLimit);
    output.integralLimit = nonNegative(output.integralLimit);
    output.derivativeTauS = nonNegative(output.derivativeTauS);
    output.deadband = nonNegative(output.deadband);
    return output;
  }
};

#endif
