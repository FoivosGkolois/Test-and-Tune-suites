#pragma once

#include <Arduino.h>
#include <math.h>

struct BenchPidConfig {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float output_limit = 0.0f;
  float integral_limit = 0.0f;
  float derivative_tau_s = 0.0f;
  float deadband = 0.0f;
};

struct BenchPidSnapshot {
  float error = 0.0f;
  float p = 0.0f;
  float i = 0.0f;
  float d = 0.0f;
  float output = 0.0f;
};

class BenchPid {
 public:
  void configure(const BenchPidConfig& config) {
    config_ = sanitize(config);
    reset();
  }

  void reset() {
    integral_ = 0.0f;
    previous_error_ = 0.0f;
    filtered_derivative_ = 0.0f;
    has_previous_ = false;
    snapshot_ = BenchPidSnapshot{};
  }

  float update(float error, float dt_s) {
    dt_s = constrainFloat(dt_s, 0.0001f, 0.1f);
    const float effective_error = applyDeadband(error);

    const float p = config_.kp * effective_error;

    if (config_.ki > 0.0f && config_.integral_limit > 0.0f) {
      integral_ += effective_error * dt_s;
      integral_ = symmetricClamp(integral_, config_.integral_limit);
    } else {
      integral_ = 0.0f;
    }
    const float i = config_.ki * integral_;

    float derivative = 0.0f;
    if (has_previous_) derivative = (effective_error - previous_error_) / dt_s;
    previous_error_ = effective_error;
    has_previous_ = true;

    if (config_.derivative_tau_s > 0.0f) {
      const float alpha = dt_s / (config_.derivative_tau_s + dt_s);
      filtered_derivative_ += alpha * (derivative - filtered_derivative_);
    } else {
      filtered_derivative_ = derivative;
    }
    const float d = config_.kd * filtered_derivative_;

    const float unclamped = p + i + d;
    const float output = symmetricClamp(unclamped, config_.output_limit);

    // Basic conditional anti-windup: undo the last integration step when the
    // output saturates in the same direction as the error.
    if (config_.ki > 0.0f && output != unclamped && effective_error * unclamped > 0.0f) {
      integral_ -= effective_error * dt_s;
      integral_ = symmetricClamp(integral_, config_.integral_limit);
    }

    snapshot_ = {effective_error, p, config_.ki * integral_, d, output};
    return output;
  }

  const BenchPidConfig& config() const { return config_; }
  const BenchPidSnapshot& snapshot() const { return snapshot_; }

 private:
  BenchPidConfig config_{};
  BenchPidSnapshot snapshot_{};
  float integral_ = 0.0f;
  float previous_error_ = 0.0f;
  float filtered_derivative_ = 0.0f;
  bool has_previous_ = false;

  static float nonNegative(float x) { return x < 0.0f ? 0.0f : x; }
  static float constrainFloat(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
  }
  static float symmetricClamp(float x, float limit) {
    if (limit <= 0.0f) return x;
    return constrainFloat(x, -limit, limit);
  }

  float applyDeadband(float error) const {
    if (config_.deadband <= 0.0f) return error;
    if (fabsf(error) <= config_.deadband) return 0.0f;
    return error > 0.0f ? error - config_.deadband : error + config_.deadband;
  }

  static BenchPidConfig sanitize(const BenchPidConfig& input) {
    BenchPidConfig out = input;
    out.kp = nonNegative(out.kp);
    out.ki = nonNegative(out.ki);
    out.kd = nonNegative(out.kd);
    out.output_limit = nonNegative(out.output_limit);
    out.integral_limit = nonNegative(out.integral_limit);
    out.derivative_tau_s = nonNegative(out.derivative_tau_s);
    out.deadband = nonNegative(out.deadband);
    return out;
  }
};
