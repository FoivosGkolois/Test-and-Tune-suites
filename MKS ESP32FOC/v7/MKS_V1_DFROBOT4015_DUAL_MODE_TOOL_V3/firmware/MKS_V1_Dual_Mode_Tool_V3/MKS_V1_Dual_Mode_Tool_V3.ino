#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>
#include <math.h>
#include <esp_timer.h>

/*
  MKS ESP32 FOC V1.0 + DFRobot 4015
  Dual-mode commissioning tool V3

  Modes:
    1. VOLTAGE FOC:
       Encoder-based sensored commutation, direct q-axis voltage command.
       Current sensing is used for measurement only.
    2. CURRENT FOC:
       Encoder + measured D/Q current + adjustable SimpleFOC current PI.
       Supports direct ±Iq bench and normalized-effort tests.

  Architecture:
    - Initialization is exclusive.
    - Runtime tasks are created only after initFOC() succeeds.
    - One fast hardware-owner task handles motor, encoder and current sensing.
    - One slow task handles UART and telemetry only.
    - No Serial output inside the fast task.
    - No second current-sense read in current mode.
*/

namespace hw {
constexpr int PWM_A = 32;
constexpr int PWM_B = 33;
constexpr int PWM_C = 25;
constexpr int ENABLE_M0 = 22;
constexpr int ENABLE_M1 = 12;
constexpr int SDA_M0 = 19;
constexpr int SCL_M0 = 18;
constexpr int CURRENT_A = 39;
constexpr int CURRENT_B = 36;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMP_GAIN = 50.0f;
constexpr uint32_t I2C_HZ = 400000UL;
constexpr int POLE_PAIRS = 11;
}

namespace limits {
constexpr float SUPPLY_V = 24.0f;
constexpr float ABS_CURRENT_A = 4.0f;
constexpr float MIN_VOLTAGE_LIMIT_V = 1.0f;
constexpr float MAX_VOLTAGE_LIMIT_V = 22.0f;
constexpr float MIN_ALIGN_V = 0.5f;
constexpr float MAX_ALIGN_V = 6.0f;

constexpr float MIN_PI_P = 0.0f;
constexpr float MAX_PI_P = 100.0f;
constexpr float MIN_PI_I = 0.0f;
constexpr float MAX_PI_I = 20000.0f;
constexpr float MIN_TF_S = 0.00001f;
constexpr float MAX_TF_S = 0.05f;

constexpr uint32_t MIN_FOC_PERIOD_US = 100;
constexpr uint32_t MAX_FOC_PERIOD_US = 2000;
constexpr uint32_t MOTION_PERIOD_US = 1000;

constexpr float MIN_CURRENT_A = 0.05f;
constexpr float MIN_UQ_V = 0.05f;
constexpr uint32_t MIN_DURATION_MS = 200;
constexpr uint32_t MAX_DURATION_MS = 120000;
constexpr float MIN_SLEW = 0.01f;
constexpr float MAX_SLEW = 200.0f;
constexpr uint32_t MIN_TELEMETRY_MS = 50;
constexpr uint32_t MAX_TELEMETRY_MS = 1000;

constexpr uint32_t FOC_STACK = 8192;
constexpr uint32_t COMM_STACK = 8192;
}

struct CurrentPI {
  float p_q = 10.0f;
  float i_q = 2.0f;
  float tf_q_s = 0.002f;
  float p_d = 10.0f;
  float i_d = 2.0f;
  float tf_d_s = 0.002f;
};

struct InitConfig {
  float voltage_limit_v = 22.0f;
  float alignment_voltage_v = 3.0f;
  uint32_t foc_period_us = 250;
  int modulation = 0; // 0=SinePWM, 1=SpaceVectorPWM
  CurrentPI pi;
};

struct CommonRun {
  int command_sign = 1;
  int display_angle_sign = -1;
  uint32_t telemetry_ms = 50;
};

struct VoltageRun {
  float uq_v = 0.50f;
  uint32_t duration_ms = 1500;
  float slew_v_s = 5.0f;
  CommonRun common;
};

struct VoltageBench {
  float uq_v = 0.50f;
  uint32_t hold_ms = 1200;
  uint32_t zero_ms = 500;
  float slew_v_s = 5.0f;
  CommonRun common;
};

struct CurrentRun {
  float effort = 0.20f;
  float iq_limit_a = 0.50f;
  uint32_t duration_ms = 1500;
  float slew_a_s = 2.0f;
  CommonRun common;
};

struct CurrentBench {
  float current_a = 0.20f;
  uint32_t hold_ms = 1200;
  uint32_t zero_ms = 500;
  float slew_a_s = 2.0f;
  CommonRun common;
};

enum class RuntimeMode : uint8_t {
  PREINIT,
  READY,
  VOLTAGE,
  CURRENT
};

enum class TestKind : uint8_t {
  NONE,
  VOLTAGE_TIMED,
  VOLTAGE_BENCH,
  CURRENT_EFFORT,
  CURRENT_BENCH
};

enum class CommandType : uint8_t {
  APPLY_PI,
  START_VOLTAGE,
  START_VOLTAGE_BENCH,
  START_CURRENT,
  START_CURRENT_BENCH,
  STOP
};

struct ControlCommand {
  CommandType type;
  uint32_t id;
  CurrentPI pi;
  VoltageRun voltage;
  VoltageBench voltage_bench;
  CurrentRun current;
  CurrentBench current_bench;
};

struct RunAccumulator {
  uint32_t n = 0;
  double sum_iq = 0.0;
  double sum_id = 0.0;
  double sum_abs_error = 0.0;
  float peak_dq = 0.0f;
};

struct ControlEvent {
  uint32_t id = 0;
  char name[28] = "";
  char result[16] = "";
  char reason[32] = "";
  uint32_t samples = 0;
  float mean_iq_a = NAN;
  float mean_id_a = NAN;
  float mae_iq_a = NAN;
  float peak_dq_a = NAN;
  float plus_mean_iq_a = NAN;
  float plus_mean_id_a = NAN;
  float minus_mean_iq_a = NAN;
  float minus_mean_id_a = NAN;
};

struct TelemetrySnapshot {
  uint32_t sequence = 0;
  uint32_t timestamp_ms = 0;
  uint32_t elapsed_ms = 0;

  RuntimeMode mode = RuntimeMode::PREINIT;
  TestKind test = TestKind::NONE;
  int bench_phase = -1;
  bool motor_enabled = false;

  char command_unit[4] = "-";
  float command_requested_user = 0.0f;
  float command_applied_user = 0.0f;
  float motor_target_user = 0.0f;
  float current_sp_user = 0.0f;

  float effort = 0.0f;
  float iq_limit_a = 0.0f;
  float iq_target_user_a = NAN;

  float iq_user_a = 0.0f;
  float id_a = 0.0f;
  float dq_mag_a = 0.0f;
  float angle_user_rad = 0.0f;
  float velocity_user_rad_s = 0.0f;
  float uq_v = 0.0f;
  float ud_v = 0.0f;

  float actual_period_us = 0.0f;
  float actual_loop_hz = 0.0f;
  float simplefoc_period_us = 0.0f;
  uint32_t missed_ticks = 0;
  uint32_t telemetry_ms = 50;

  CurrentPI pi;
};

TwoWire encoder_bus(0);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(hw::PWM_A, hw::PWM_B, hw::PWM_C, hw::ENABLE_M0);
BLDCMotor motor(hw::POLE_PAIRS);
InlineCurrentSense current_sense(hw::SHUNT_OHM, hw::AMP_GAIN, hw::CURRENT_A, hw::CURRENT_B);

InitConfig init_cfg;
CurrentPI effective_pi;

RuntimeMode runtime_mode = RuntimeMode::PREINIT;
TestKind active_test = TestKind::NONE;
bool initialization_complete = false;
bool runtime_started = false;

QueueHandle_t command_queue = nullptr;
QueueHandle_t event_queue = nullptr;
TaskHandle_t foc_task_handle = nullptr;
TaskHandle_t comm_task_handle = nullptr;
esp_timer_handle_t foc_timer = nullptr;

portMUX_TYPE snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
TelemetrySnapshot snapshot;

String preinit_rx_line;

uint32_t active_command_id = 0;
uint32_t run_start_ms = 0;
uint32_t phase_start_ms = 0;
uint32_t last_motion_us = 0;
uint32_t missed_ticks = 0;
int bench_phase = -1;

VoltageRun active_voltage;
VoltageBench active_voltage_bench;
CurrentRun active_current;
CurrentBench active_current_bench;

float requested_command_internal = 0.0f;
float applied_command_internal = 0.0f;
float angle_zero_internal_rad = 0.0f;

float voltage_monitor_q = 0.0f;
float voltage_monitor_d = 0.0f;
bool voltage_monitor_initialized = false;

RunAccumulator primary_acc;
RunAccumulator plus_acc;
RunAccumulator minus_acc;

const char* modeName(RuntimeMode mode) {
  switch (mode) {
    case RuntimeMode::PREINIT: return "PREINIT";
    case RuntimeMode::READY: return "READY";
    case RuntimeMode::VOLTAGE: return "VOLTAGE";
    case RuntimeMode::CURRENT: return "CURRENT";
  }
  return "UNKNOWN";
}

const char* testName(TestKind test) {
  switch (test) {
    case TestKind::NONE: return "NONE";
    case TestKind::VOLTAGE_TIMED: return "VOLTAGE_TIMED";
    case TestKind::VOLTAGE_BENCH: return "VOLTAGE_BENCH";
    case TestKind::CURRENT_EFFORT: return "CURRENT_EFFORT";
    case TestKind::CURRENT_BENCH: return "CURRENT_BENCH";
  }
  return "UNKNOWN";
}

void copyText(char* destination, size_t size, const char* source) {
  if (size == 0) return;
  size_t i = 0;
  for (; source[i] && i + 1 < size; ++i) destination[i] = source[i];
  destination[i] = '\0';
}

bool finiteFloat(float value) {
  return !isnan(value) && !isinf(value);
}

void hardOutputsOff() {
  pinMode(hw::ENABLE_M0, OUTPUT);
  pinMode(hw::ENABLE_M1, OUTPUT);
  digitalWrite(hw::ENABLE_M0, LOW);
  digitalWrite(hw::ENABLE_M1, LOW);
}

void printField(const char* key, const char* value) {
  Serial.print(','); Serial.print(key); Serial.print('='); Serial.print(value);
}
void printField(const char* key, int value) {
  Serial.print(','); Serial.print(key); Serial.print('='); Serial.print(value);
}
void printField(const char* key, uint32_t value) {
  Serial.print(','); Serial.print(key); Serial.print('='); Serial.print(value);
}
void printField(const char* key, float value, int decimals = 6) {
  Serial.print(','); Serial.print(key); Serial.print('='); Serial.print(value, decimals);
}

void sendAck(uint32_t id, const char* name, const char* detail = "OK") {
  Serial.print("ACK"); printField("id", id); printField("name", name); printField("detail", detail); Serial.println();
}
void sendNack(uint32_t id, const char* name, const char* reason) {
  Serial.print("NACK"); printField("id", id); printField("name", name); printField("reason", reason); Serial.println();
}
void sendEvent(const char* level, const char* name, const char* detail = "") {
  Serial.print("EVT"); printField("level", level); printField("name", name);
  if (detail && detail[0]) printField("detail", detail);
  Serial.println();
}

int keyStart(const String& line, const char* key) {
  String token = String(key) + "=";
  int index = line.indexOf(token);
  return index < 0 ? -1 : index + token.length();
}

String getStringKV(const String& line, const char* key, const String& fallback = "") {
  int start = keyStart(line, key);
  if (start < 0) return fallback;
  int end = line.indexOf(',', start);
  if (end < 0) end = line.length();
  String value = line.substring(start, end);
  value.trim();
  return value;
}

float getFloatKV(const String& line, const char* key, float fallback) {
  String value = getStringKV(line, key, "");
  return value.length() ? value.toFloat() : fallback;
}
int getIntKV(const String& line, const char* key, int fallback) {
  String value = getStringKV(line, key, "");
  return value.length() ? (int)value.toInt() : fallback;
}
uint32_t getUIntKV(const String& line, const char* key, uint32_t fallback) {
  String value = getStringKV(line, key, "");
  return value.length() ? (uint32_t)value.toInt() : fallback;
}

CurrentPI parsePI(const String& line, const CurrentPI& fallback) {
  CurrentPI pi = fallback;
  pi.p_q = getFloatKV(line, "p_q", pi.p_q);
  pi.i_q = getFloatKV(line, "i_q", pi.i_q);
  pi.tf_q_s = getFloatKV(line, "tf_q_s", pi.tf_q_s);
  pi.p_d = getFloatKV(line, "p_d", pi.p_d);
  pi.i_d = getFloatKV(line, "i_d", pi.i_d);
  pi.tf_d_s = getFloatKV(line, "tf_d_s", pi.tf_d_s);
  return pi;
}

bool validatePI(const CurrentPI& pi, String& why) {
  if (!finiteFloat(pi.p_q) || pi.p_q < limits::MIN_PI_P || pi.p_q > limits::MAX_PI_P) { why = "P_Q_RANGE"; return false; }
  if (!finiteFloat(pi.i_q) || pi.i_q < limits::MIN_PI_I || pi.i_q > limits::MAX_PI_I) { why = "I_Q_RANGE"; return false; }
  if (!finiteFloat(pi.tf_q_s) || pi.tf_q_s < limits::MIN_TF_S || pi.tf_q_s > limits::MAX_TF_S) { why = "TF_Q_RANGE"; return false; }
  if (!finiteFloat(pi.p_d) || pi.p_d < limits::MIN_PI_P || pi.p_d > limits::MAX_PI_P) { why = "P_D_RANGE"; return false; }
  if (!finiteFloat(pi.i_d) || pi.i_d < limits::MIN_PI_I || pi.i_d > limits::MAX_PI_I) { why = "I_D_RANGE"; return false; }
  if (!finiteFloat(pi.tf_d_s) || pi.tf_d_s < limits::MIN_TF_S || pi.tf_d_s > limits::MAX_TF_S) { why = "TF_D_RANGE"; return false; }
  return true;
}

bool validateCommon(const CommonRun& common, String& why) {
  if (common.command_sign != -1 && common.command_sign != 1) { why = "COMMAND_SIGN"; return false; }
  if (common.display_angle_sign != -1 && common.display_angle_sign != 1) { why = "DISPLAY_SIGN"; return false; }
  if (common.telemetry_ms < limits::MIN_TELEMETRY_MS || common.telemetry_ms > limits::MAX_TELEMETRY_MS) { why = "TELEMETRY_RANGE"; return false; }
  return true;
}

bool validateInit(const InitConfig& cfg, String& why) {
  if (!finiteFloat(cfg.voltage_limit_v) || cfg.voltage_limit_v < limits::MIN_VOLTAGE_LIMIT_V || cfg.voltage_limit_v > limits::MAX_VOLTAGE_LIMIT_V) { why = "VOLTAGE_LIMIT_RANGE"; return false; }
  if (!finiteFloat(cfg.alignment_voltage_v) || cfg.alignment_voltage_v < limits::MIN_ALIGN_V || cfg.alignment_voltage_v > limits::MAX_ALIGN_V || cfg.alignment_voltage_v > cfg.voltage_limit_v) { why = "ALIGNMENT_VOLTAGE_RANGE"; return false; }
  if (cfg.foc_period_us < limits::MIN_FOC_PERIOD_US || cfg.foc_period_us > limits::MAX_FOC_PERIOD_US) { why = "FOC_PERIOD_RANGE"; return false; }
  if (cfg.modulation != 0 && cfg.modulation != 1) { why = "MODULATION_VALUE"; return false; }
  return validatePI(cfg.pi, why);
}

bool validateVoltageRun(const VoltageRun& cfg, String& why) {
  if (!finiteFloat(cfg.uq_v) || fabsf(cfg.uq_v) < limits::MIN_UQ_V || fabsf(cfg.uq_v) > init_cfg.voltage_limit_v) { why = "UQ_RANGE"; return false; }
  if (cfg.duration_ms < limits::MIN_DURATION_MS || cfg.duration_ms > limits::MAX_DURATION_MS) { why = "DURATION_RANGE"; return false; }
  if (!finiteFloat(cfg.slew_v_s) || cfg.slew_v_s < limits::MIN_SLEW || cfg.slew_v_s > limits::MAX_SLEW) { why = "VOLTAGE_SLEW_RANGE"; return false; }
  return validateCommon(cfg.common, why);
}

bool validateVoltageBench(const VoltageBench& cfg, String& why) {
  if (!finiteFloat(cfg.uq_v) || cfg.uq_v < limits::MIN_UQ_V || cfg.uq_v > init_cfg.voltage_limit_v) { why = "BENCH_UQ_RANGE"; return false; }
  if (cfg.hold_ms < limits::MIN_DURATION_MS || cfg.hold_ms > limits::MAX_DURATION_MS) { why = "BENCH_HOLD_RANGE"; return false; }
  if (cfg.zero_ms > limits::MAX_DURATION_MS) { why = "BENCH_ZERO_RANGE"; return false; }
  if (!finiteFloat(cfg.slew_v_s) || cfg.slew_v_s < limits::MIN_SLEW || cfg.slew_v_s > limits::MAX_SLEW) { why = "VOLTAGE_SLEW_RANGE"; return false; }
  return validateCommon(cfg.common, why);
}

bool validateCurrentRun(const CurrentRun& cfg, String& why) {
  if (!finiteFloat(cfg.effort) || cfg.effort < -1.0f || cfg.effort > 1.0f) { why = "EFFORT_RANGE"; return false; }
  if (!finiteFloat(cfg.iq_limit_a) || cfg.iq_limit_a < limits::MIN_CURRENT_A || cfg.iq_limit_a > limits::ABS_CURRENT_A) { why = "IQ_LIMIT_RANGE"; return false; }
  if (cfg.duration_ms < limits::MIN_DURATION_MS || cfg.duration_ms > limits::MAX_DURATION_MS) { why = "DURATION_RANGE"; return false; }
  if (!finiteFloat(cfg.slew_a_s) || cfg.slew_a_s < limits::MIN_SLEW || cfg.slew_a_s > limits::MAX_SLEW) { why = "CURRENT_SLEW_RANGE"; return false; }
  return validateCommon(cfg.common, why);
}

bool validateCurrentBench(const CurrentBench& cfg, String& why) {
  if (!finiteFloat(cfg.current_a) || cfg.current_a < limits::MIN_CURRENT_A || cfg.current_a > limits::ABS_CURRENT_A) { why = "BENCH_CURRENT_RANGE"; return false; }
  if (cfg.hold_ms < limits::MIN_DURATION_MS || cfg.hold_ms > limits::MAX_DURATION_MS) { why = "BENCH_HOLD_RANGE"; return false; }
  if (cfg.zero_ms > limits::MAX_DURATION_MS) { why = "BENCH_ZERO_RANGE"; return false; }
  if (!finiteFloat(cfg.slew_a_s) || cfg.slew_a_s < limits::MIN_SLEW || cfg.slew_a_s > limits::MAX_SLEW) { why = "CURRENT_SLEW_RANGE"; return false; }
  return validateCommon(cfg.common, why);
}

void configureMotorBeforeInit() {
  driver.voltage_power_supply = limits::SUPPLY_V;
  driver.voltage_limit = init_cfg.voltage_limit_v;

  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = init_cfg.modulation == 1
      ? FOCModulationType::SpaceVectorPWM
      : FOCModulationType::SinePWM;
  motor.voltage_limit = init_cfg.voltage_limit_v;
  motor.current_limit = limits::ABS_CURRENT_A;
  motor.voltage_sensor_align = init_cfg.alignment_voltage_v;
  motor.motion_downsample = 0;
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  motor.feed_forward_voltage = {0.0f, 0.0f};
  motor.feed_forward_current = {0.0f, 0.0f};
}

void applyPIToMotor(const CurrentPI& pi) {
  motor.PID_current_q.P = pi.p_q;
  motor.PID_current_q.I = pi.i_q;
  motor.PID_current_q.D = 0.0f;
  motor.PID_current_q.limit = init_cfg.voltage_limit_v;
  motor.PID_current_q.output_ramp = NOT_SET;

  motor.PID_current_d.P = pi.p_d;
  motor.PID_current_d.I = pi.i_d;
  motor.PID_current_d.D = 0.0f;
  motor.PID_current_d.limit = init_cfg.voltage_limit_v;
  motor.PID_current_d.output_ramp = NOT_SET;

  motor.LPF_current_q.Tf = pi.tf_q_s;
  motor.LPF_current_d.Tf = pi.tf_d_s;
  motor.PID_current_q.reset();
  motor.PID_current_d.reset();
  effective_pi = pi;
}

TelemetrySnapshot readSnapshot() {
  TelemetrySnapshot copy;
  portENTER_CRITICAL(&snapshot_mux);
  copy = snapshot;
  portEXIT_CRITICAL(&snapshot_mux);
  return copy;
}

void writeSnapshot(const TelemetrySnapshot& value) {
  portENTER_CRITICAL(&snapshot_mux);
  snapshot = value;
  portEXIT_CRITICAL(&snapshot_mux);
}

void resetAccumulator(RunAccumulator& acc) {
  acc = RunAccumulator{};
}

void addSample(RunAccumulator& acc, float target_iq, float iq, float id, bool use_error) {
  acc.n++;
  acc.sum_iq += iq;
  acc.sum_id += id;
  if (use_error) acc.sum_abs_error += fabsf(iq - target_iq);
  acc.peak_dq = max(acc.peak_dq, sqrtf(iq * iq + id * id));
}

float accMeanIq(const RunAccumulator& acc) {
  return acc.n ? (float)(acc.sum_iq / acc.n) : NAN;
}
float accMeanId(const RunAccumulator& acc) {
  return acc.n ? (float)(acc.sum_id / acc.n) : NAN;
}
float accMae(const RunAccumulator& acc) {
  return acc.n ? (float)(acc.sum_abs_error / acc.n) : NAN;
}

void queueDoneEvent(uint32_t id, const char* name, const char* result, const char* reason) {
  ControlEvent event;
  event.id = id;
  copyText(event.name, sizeof(event.name), name);
  copyText(event.result, sizeof(event.result), result);
  copyText(event.reason, sizeof(event.reason), reason);

  if (active_test == TestKind::VOLTAGE_TIMED || active_test == TestKind::CURRENT_EFFORT) {
    event.samples = primary_acc.n;
    event.mean_iq_a = accMeanIq(primary_acc);
    event.mean_id_a = accMeanId(primary_acc);
    event.mae_iq_a = active_test == TestKind::CURRENT_EFFORT ? accMae(primary_acc) : NAN;
    event.peak_dq_a = primary_acc.peak_dq;
  } else {
    event.samples = plus_acc.n + minus_acc.n;
    event.plus_mean_iq_a = accMeanIq(plus_acc);
    event.plus_mean_id_a = accMeanId(plus_acc);
    event.minus_mean_iq_a = accMeanIq(minus_acc);
    event.minus_mean_id_a = accMeanId(minus_acc);
    event.peak_dq_a = max(plus_acc.peak_dq, minus_acc.peak_dq);
  }

  xQueueSend(event_queue, &event, 0);
}

void updateReadySnapshot() {
  TelemetrySnapshot s = readSnapshot();
  s.sequence++;
  s.timestamp_ms = millis();
  s.mode = RuntimeMode::READY;
  s.test = TestKind::NONE;
  s.bench_phase = -1;
  s.motor_enabled = false;
  copyText(s.command_unit, sizeof(s.command_unit), "-");
  s.command_requested_user = 0.0f;
  s.command_applied_user = 0.0f;
  s.motor_target_user = 0.0f;
  s.current_sp_user = 0.0f;
  s.iq_target_user_a = NAN;
  s.pi = effective_pi;
  s.missed_ticks = missed_ticks;
  writeSnapshot(s);
}

void prepareMode(RuntimeMode mode) {
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  if (motor.enabled) {
    motor.loopFOC();
    motor.disable();
  }
  hardOutputsOff();

  motor.PID_current_q.reset();
  motor.PID_current_d.reset();
  motor.feed_forward_voltage = {0.0f, 0.0f};
  motor.feed_forward_current = {0.0f, 0.0f};

  if (mode == RuntimeMode::VOLTAGE) {
    motor.torque_controller = TorqueControlType::voltage;
  } else {
    motor.torque_controller = TorqueControlType::foc_current;
  }

  voltage_monitor_q = 0.0f;
  voltage_monitor_d = 0.0f;
  voltage_monitor_initialized = false;
}

void stopRun(const char* result, const char* reason) {
  const TestKind finished_test = active_test;
  const uint32_t finished_id = active_command_id;
  const char* finished_name = testName(finished_test);

  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  if (motor.enabled) {
    motor.loopFOC();
    motor.disable();
  }
  hardOutputsOff();
  motor.PID_current_q.reset();
  motor.PID_current_d.reset();

  runtime_mode = RuntimeMode::READY;
  requested_command_internal = 0.0f;
  applied_command_internal = 0.0f;
  bench_phase = -1;

  queueDoneEvent(finished_id, finished_name, result, reason);
  active_test = TestKind::NONE;
  updateReadySnapshot();
}

void beginVoltageRun(const ControlCommand& command) {
  if (runtime_mode != RuntimeMode::READY) {
    active_test = TestKind::VOLTAGE_TIMED;
    queueDoneEvent(command.id, "VOLTAGE_TIMED", "FAIL", "BUSY");
    active_test = TestKind::NONE;
    return;
  }

  prepareMode(RuntimeMode::VOLTAGE);
  active_command_id = command.id;
  active_test = TestKind::VOLTAGE_TIMED;
  active_voltage = command.voltage;
  requested_command_internal = (float)active_voltage.common.command_sign * active_voltage.uq_v;
  applied_command_internal = 0.0f;
  sensor.update();
  angle_zero_internal_rad = motor.shaftAngle();
  run_start_ms = millis();
  phase_start_ms = run_start_ms;
  last_motion_us = micros();
  resetAccumulator(primary_acc);

  motor.enable();
  runtime_mode = RuntimeMode::VOLTAGE;
}

void beginVoltageBench(const ControlCommand& command) {
  if (runtime_mode != RuntimeMode::READY) {
    active_test = TestKind::VOLTAGE_BENCH;
    queueDoneEvent(command.id, "VOLTAGE_BENCH", "FAIL", "BUSY");
    active_test = TestKind::NONE;
    return;
  }

  prepareMode(RuntimeMode::VOLTAGE);
  active_command_id = command.id;
  active_test = TestKind::VOLTAGE_BENCH;
  active_voltage_bench = command.voltage_bench;
  requested_command_internal = (float)active_voltage_bench.common.command_sign * active_voltage_bench.uq_v;
  applied_command_internal = 0.0f;
  sensor.update();
  angle_zero_internal_rad = motor.shaftAngle();
  run_start_ms = millis();
  phase_start_ms = run_start_ms;
  last_motion_us = micros();
  bench_phase = 0;
  resetAccumulator(plus_acc);
  resetAccumulator(minus_acc);

  motor.enable();
  runtime_mode = RuntimeMode::VOLTAGE;
}

void beginCurrentRun(const ControlCommand& command) {
  if (runtime_mode != RuntimeMode::READY) {
    active_test = TestKind::CURRENT_EFFORT;
    queueDoneEvent(command.id, "CURRENT_EFFORT", "FAIL", "BUSY");
    active_test = TestKind::NONE;
    return;
  }

  prepareMode(RuntimeMode::CURRENT);
  active_command_id = command.id;
  active_test = TestKind::CURRENT_EFFORT;
  active_current = command.current;
  requested_command_internal = constrain(
      (float)active_current.common.command_sign * active_current.effort * active_current.iq_limit_a,
      -limits::ABS_CURRENT_A,
      limits::ABS_CURRENT_A);
  applied_command_internal = 0.0f;
  sensor.update();
  angle_zero_internal_rad = motor.shaftAngle();
  run_start_ms = millis();
  phase_start_ms = run_start_ms;
  last_motion_us = micros();
  resetAccumulator(primary_acc);

  motor.enable();
  runtime_mode = RuntimeMode::CURRENT;
}

void beginCurrentBench(const ControlCommand& command) {
  if (runtime_mode != RuntimeMode::READY) {
    active_test = TestKind::CURRENT_BENCH;
    queueDoneEvent(command.id, "CURRENT_BENCH", "FAIL", "BUSY");
    active_test = TestKind::NONE;
    return;
  }

  prepareMode(RuntimeMode::CURRENT);
  active_command_id = command.id;
  active_test = TestKind::CURRENT_BENCH;
  active_current_bench = command.current_bench;
  requested_command_internal = (float)active_current_bench.common.command_sign * active_current_bench.current_a;
  applied_command_internal = 0.0f;
  sensor.update();
  angle_zero_internal_rad = motor.shaftAngle();
  run_start_ms = millis();
  phase_start_ms = run_start_ms;
  last_motion_us = micros();
  bench_phase = 0;
  resetAccumulator(plus_acc);
  resetAccumulator(minus_acc);

  motor.enable();
  runtime_mode = RuntimeMode::CURRENT;
}

void processControlCommands() {
  ControlCommand command;
  while (xQueueReceive(command_queue, &command, 0) == pdTRUE) {
    switch (command.type) {
      case CommandType::APPLY_PI:
        if (runtime_mode != RuntimeMode::READY) {
          active_test = TestKind::CURRENT_EFFORT;
          queueDoneEvent(command.id, "APPLY_PI", "FAIL", "BUSY");
          active_test = TestKind::NONE;
        } else {
          applyPIToMotor(command.pi);
          ControlEvent event;
          event.id = command.id;
          copyText(event.name, sizeof(event.name), "APPLY_PI");
          copyText(event.result, sizeof(event.result), "PASS");
          copyText(event.reason, sizeof(event.reason), "APPLIED");
          xQueueSend(event_queue, &event, 0);
          updateReadySnapshot();
        }
        break;

      case CommandType::START_VOLTAGE:
        beginVoltageRun(command);
        break;
      case CommandType::START_VOLTAGE_BENCH:
        beginVoltageBench(command);
        break;
      case CommandType::START_CURRENT:
        beginCurrentRun(command);
        break;
      case CommandType::START_CURRENT_BENCH:
        beginCurrentBench(command);
        break;

      case CommandType::STOP:
        if (runtime_mode == RuntimeMode::VOLTAGE || runtime_mode == RuntimeMode::CURRENT) {
          stopRun("ABORT", "USER_STOP");
        }
        break;
    }
  }
}

void updateBenchTarget() {
  const uint32_t phase_elapsed = millis() - phase_start_ms;

  if (active_test == TestKind::VOLTAGE_BENCH) {
    if (bench_phase == 0 && phase_elapsed >= active_voltage_bench.hold_ms) {
      bench_phase = 1; phase_start_ms = millis();
    } else if (bench_phase == 1 && phase_elapsed >= active_voltage_bench.zero_ms) {
      bench_phase = 2; phase_start_ms = millis();
    } else if (bench_phase == 2 && phase_elapsed >= active_voltage_bench.hold_ms) {
      stopRun("COMPLETE", "SEQUENCE_COMPLETE");
      return;
    }

    if (bench_phase == 0) requested_command_internal = (float)active_voltage_bench.common.command_sign * active_voltage_bench.uq_v;
    else if (bench_phase == 1) requested_command_internal = 0.0f;
    else requested_command_internal = -(float)active_voltage_bench.common.command_sign * active_voltage_bench.uq_v;
  }

  if (active_test == TestKind::CURRENT_BENCH) {
    if (bench_phase == 0 && phase_elapsed >= active_current_bench.hold_ms) {
      bench_phase = 1; phase_start_ms = millis();
    } else if (bench_phase == 1 && phase_elapsed >= active_current_bench.zero_ms) {
      bench_phase = 2; phase_start_ms = millis();
    } else if (bench_phase == 2 && phase_elapsed >= active_current_bench.hold_ms) {
      stopRun("COMPLETE", "SEQUENCE_COMPLETE");
      return;
    }

    if (bench_phase == 0) requested_command_internal = (float)active_current_bench.common.command_sign * active_current_bench.current_a;
    else if (bench_phase == 1) requested_command_internal = 0.0f;
    else requested_command_internal = -(float)active_current_bench.common.command_sign * active_current_bench.current_a;
  }
}

float activeSlew() {
  switch (active_test) {
    case TestKind::VOLTAGE_TIMED: return active_voltage.slew_v_s;
    case TestKind::VOLTAGE_BENCH: return active_voltage_bench.slew_v_s;
    case TestKind::CURRENT_EFFORT: return active_current.slew_a_s;
    case TestKind::CURRENT_BENCH: return active_current_bench.slew_a_s;
    default: return 1.0f;
  }
}

CommonRun activeCommon() {
  switch (active_test) {
    case TestKind::VOLTAGE_TIMED: return active_voltage.common;
    case TestKind::VOLTAGE_BENCH: return active_voltage_bench.common;
    case TestKind::CURRENT_EFFORT: return active_current.common;
    case TestKind::CURRENT_BENCH: return active_current_bench.common;
    default: return CommonRun{};
  }
}

void updateVoltageCurrentMonitor(float dt_s) {
  DQCurrent_s measured = current_sense.getFOCCurrents(motor.electrical_angle);
  float tf = max(effective_pi.tf_q_s, 0.00001f);
  float alpha = dt_s / (tf + dt_s);
  alpha = constrain(alpha, 0.0f, 1.0f);

  if (!voltage_monitor_initialized) {
    voltage_monitor_q = measured.q;
    voltage_monitor_d = measured.d;
    voltage_monitor_initialized = true;
  } else {
    voltage_monitor_q += alpha * (measured.q - voltage_monitor_q);
    voltage_monitor_d += alpha * (measured.d - voltage_monitor_d);
  }
}

void updateSnapshot(float actual_period_us) {
  CommonRun common = activeCommon();
  TelemetrySnapshot s = readSnapshot();
  s.sequence++;
  s.timestamp_ms = millis();
  s.elapsed_ms = millis() - run_start_ms;
  s.mode = runtime_mode;
  s.test = active_test;
  s.bench_phase = bench_phase;
  s.motor_enabled = motor.enabled;
  s.pi = effective_pi;
  s.missed_ticks = missed_ticks;
  s.telemetry_ms = common.telemetry_ms;

  const int sign = common.command_sign;
  const int angle_sign = common.display_angle_sign;
  copyText(s.command_unit, sizeof(s.command_unit), runtime_mode == RuntimeMode::VOLTAGE ? "V" : "A");
  s.command_requested_user = (float)sign * requested_command_internal;
  s.command_applied_user = (float)sign * applied_command_internal;
  s.motor_target_user = (float)sign * motor.target;
  s.current_sp_user = (float)sign * motor.current_sp;

  if (active_test == TestKind::CURRENT_EFFORT) {
    s.effort = active_current.effort;
    s.iq_limit_a = active_current.iq_limit_a;
    s.iq_target_user_a = (float)sign * applied_command_internal;
  } else if (active_test == TestKind::CURRENT_BENCH) {
    s.effort = 0.0f;
    s.iq_limit_a = active_current_bench.current_a;
    s.iq_target_user_a = (float)sign * applied_command_internal;
  } else {
    s.effort = 0.0f;
    s.iq_limit_a = 0.0f;
    s.iq_target_user_a = NAN;
  }

  const float iq_internal = runtime_mode == RuntimeMode::CURRENT ? motor.current.q : voltage_monitor_q;
  const float id_internal = runtime_mode == RuntimeMode::CURRENT ? motor.current.d : voltage_monitor_d;
  s.iq_user_a = (float)sign * iq_internal;
  s.id_a = id_internal;
  s.dq_mag_a = sqrtf(iq_internal * iq_internal + id_internal * id_internal);

  s.angle_user_rad = (float)angle_sign * (motor.shaft_angle - angle_zero_internal_rad);
  s.velocity_user_rad_s = (float)angle_sign * motor.shaft_velocity;
  s.uq_v = motor.voltage.q;
  s.ud_v = motor.voltage.d;
  s.actual_period_us = actual_period_us;
  s.actual_loop_hz = actual_period_us > 0.0f ? 1000000.0f / actual_period_us : 0.0f;
  s.simplefoc_period_us = (float)motor.loopfoc_time_us;
  writeSnapshot(s);
}

void collectRunSample() {
  TelemetrySnapshot s = readSnapshot();
  const uint32_t phase_elapsed = millis() - phase_start_ms;

  if (active_test == TestKind::VOLTAGE_TIMED) {
    if (s.elapsed_ms >= 200) addSample(primary_acc, 0.0f, s.iq_user_a, s.id_a, false);
  } else if (active_test == TestKind::CURRENT_EFFORT) {
    if (s.elapsed_ms >= 200) addSample(primary_acc, s.iq_target_user_a, s.iq_user_a, s.id_a, true);
  } else if (active_test == TestKind::VOLTAGE_BENCH) {
    if (bench_phase == 0 && phase_elapsed >= 200) addSample(plus_acc, 0.0f, s.iq_user_a, s.id_a, false);
    if (bench_phase == 2 && phase_elapsed >= 200) addSample(minus_acc, 0.0f, s.iq_user_a, s.id_a, false);
  } else if (active_test == TestKind::CURRENT_BENCH) {
    if (bench_phase == 0 && phase_elapsed >= 200) addSample(plus_acc, s.iq_target_user_a, s.iq_user_a, s.id_a, true);
    if (bench_phase == 2 && phase_elapsed >= 200) addSample(minus_acc, s.iq_target_user_a, s.iq_user_a, s.id_a, true);
  }
}

void updateRunCompletion() {
  const uint32_t elapsed = millis() - run_start_ms;
  if (active_test == TestKind::VOLTAGE_TIMED && elapsed >= active_voltage.duration_ms) {
    stopRun("COMPLETE", "DURATION");
  } else if (active_test == TestKind::CURRENT_EFFORT && elapsed >= active_current.duration_ms) {
    stopRun("COMPLETE", "DURATION");
  }
}

void runControlStep(uint32_t notification_count, float actual_period_us) {
  if (notification_count > 1) missed_ticks += notification_count - 1;
  processControlCommands();

  if (runtime_mode != RuntimeMode::VOLTAGE && runtime_mode != RuntimeMode::CURRENT) return;

  const uint32_t now_us = micros();
  const bool motion_due = now_us - last_motion_us >= limits::MOTION_PERIOD_US;

  if (motion_due) {
    float dt = (now_us - last_motion_us) * 1e-6f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.001f;
    last_motion_us = now_us;

    if (active_test == TestKind::VOLTAGE_BENCH || active_test == TestKind::CURRENT_BENCH) {
      updateBenchTarget();
      if (runtime_mode != RuntimeMode::VOLTAGE && runtime_mode != RuntimeMode::CURRENT) return;
    }

    const float max_delta = activeSlew() * dt;
    const float delta = constrain(
        requested_command_internal - applied_command_internal,
        -max_delta,
        max_delta);

    const float command_limit = runtime_mode == RuntimeMode::VOLTAGE
        ? init_cfg.voltage_limit_v
        : limits::ABS_CURRENT_A;

    applied_command_internal = constrain(
        applied_command_internal + delta,
        -command_limit,
        command_limit);

    motor.move(applied_command_internal);
  }

  motor.loopFOC();

  if (motion_due) {
    if (runtime_mode == RuntimeMode::VOLTAGE) {
      updateVoltageCurrentMonitor(0.001f);
    }
    updateSnapshot(actual_period_us);
    collectRunSample();
    updateRunCompletion();
  }
}

void focTask(void* argument) {
  (void)argument;
  uint32_t previous_start_us = 0;
  for (;;) {
    uint32_t notification_count = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t now_us = micros();
    float actual_period_us = previous_start_us == 0
        ? (float)init_cfg.foc_period_us
        : (float)(now_us - previous_start_us);
    previous_start_us = now_us;
    runControlStep(notification_count, actual_period_us);
  }
}

void focTimerCallback(void* argument) {
  (void)argument;
  if (foc_task_handle != nullptr) xTaskNotifyGive(foc_task_handle);
}

void sendHello() {
  Serial.print("HELLO");
  printField("firmware", "MKS_V1_DUAL_MODE_TOOL_V3");
  printField("board", "MKS_ESP32_FOC_V1_M0");
  printField("motor", "DFROBOT_4015_11PP");
  printField("simplefoc", "2.4.0");
  printField("modes", "VOLTAGE_CURRENT");
  Serial.println();
}

void sendStatus() {
  TelemetrySnapshot s = readSnapshot();
  Serial.print("STATUS");
  printField("state", modeName(s.mode));
  printField("test", testName(s.test));
  printField("initialized", initialization_complete ? 1 : 0);
  printField("runtime_started", runtime_started ? 1 : 0);
  printField("motor_enabled", s.motor_enabled ? 1 : 0);
  printField("loop_hz", s.actual_loop_hz, 2);
  printField("missed_ticks", s.missed_ticks);
  Serial.println();
}

void sendEffectiveConfig() {
  Serial.print("CONFIG_EFFECTIVE");
  printField("voltage_limit_v", init_cfg.voltage_limit_v, 5);
  printField("alignment_voltage_v", init_cfg.alignment_voltage_v, 5);
  printField("foc_period_us", init_cfg.foc_period_us);
  printField("modulation", init_cfg.modulation == 1 ? "SpaceVectorPWM" : "SinePWM");
  printField("p_q", effective_pi.p_q, 7);
  printField("i_q", effective_pi.i_q, 7);
  printField("tf_q_s", effective_pi.tf_q_s, 8);
  printField("p_d", effective_pi.p_d, 7);
  printField("i_d", effective_pi.i_d, 7);
  printField("tf_d_s", effective_pi.tf_d_s, 8);
  Serial.println();
}

void sendAlignment() {
  Serial.print("ALIGNMENT");
  printField("zero_el_rad", motor.zero_electric_angle, 8);
  printField("sensor_direction", motor.sensor_direction == Direction::CCW ? "CCW" : "CW");
  printField("pin_a", current_sense.pinA);
  printField("pin_b", current_sense.pinB);
  printField("pin_c", current_sense.pinC);
  printField("gain_a", current_sense.gain_a, 8);
  printField("gain_b", current_sense.gain_b, 8);
  printField("gain_c", current_sense.gain_c, 8);
  Serial.println();
}

void sendTelemetry(const TelemetrySnapshot& s) {
  Serial.print("SAMPLE");
  printField("t_ms", s.timestamp_ms);
  printField("elapsed_ms", s.elapsed_ms);
  printField("mode", modeName(s.mode));
  printField("test", testName(s.test));
  printField("bench_phase", s.bench_phase);
  printField("command_unit", s.command_unit);
  printField("command_requested_user", s.command_requested_user, 6);
  printField("command_applied_user", s.command_applied_user, 6);
  printField("motor_target_user", s.motor_target_user, 6);
  printField("current_sp_user", s.current_sp_user, 6);
  printField("effort", s.effort, 5);
  printField("iq_limit_a", s.iq_limit_a, 5);
  printField("iq_target_user_a", s.iq_target_user_a, 6);
  printField("iq_user_a", s.iq_user_a, 6);
  printField("id_a", s.id_a, 6);
  printField("dq_mag_a", s.dq_mag_a, 6);
  printField("angle_user_rad", s.angle_user_rad, 6);
  printField("velocity_user_rad_s", s.velocity_user_rad_s, 6);
  printField("uq_v", s.uq_v, 6);
  printField("ud_v", s.ud_v, 6);
  printField("actual_period_us", s.actual_period_us, 2);
  printField("actual_loop_hz", s.actual_loop_hz, 2);
  printField("simplefoc_period_us", s.simplefoc_period_us, 2);
  printField("missed_ticks", s.missed_ticks);
  Serial.println();
}

void sendControlEvent(const ControlEvent& event) {
  Serial.print("DONE");
  printField("id", event.id);
  printField("name", event.name);
  printField("result", event.result);
  printField("reason", event.reason);
  printField("samples", event.samples);
  printField("mean_iq_user_a", event.mean_iq_a, 7);
  printField("mean_id_a", event.mean_id_a, 7);
  printField("mae_iq_a", event.mae_iq_a, 7);
  printField("peak_dq_a", event.peak_dq_a, 7);
  printField("plus_mean_iq_a", event.plus_mean_iq_a, 7);
  printField("plus_mean_id_a", event.plus_mean_id_a, 7);
  printField("minus_mean_iq_a", event.minus_mean_iq_a, 7);
  printField("minus_mean_id_a", event.minus_mean_id_a, 7);
  Serial.println();

  if (strcmp(event.name, "APPLY_PI") == 0 && strcmp(event.result, "PASS") == 0) {
    sendEffectiveConfig();
  }
}

bool queueControlCommand(const ControlCommand& command, const char* name) {
  if (xQueueSend(command_queue, &command, pdMS_TO_TICKS(20)) != pdTRUE) {
    sendNack(command.id, name, "COMMAND_QUEUE_FULL");
    return false;
  }
  sendAck(command.id, name, "QUEUED");
  return true;
}

CommonRun parseCommon(const String& line) {
  CommonRun common;
  common.command_sign = getIntKV(line, "command_sign", common.command_sign);
  common.display_angle_sign = getIntKV(line, "display_angle_sign", common.display_angle_sign);
  common.telemetry_ms = getUIntKV(line, "telemetry_ms", common.telemetry_ms);
  return common;
}

void handleRuntimeCommand(const String& line) {
  if (!line.startsWith("CMD,")) return;

  uint32_t id = getUIntKV(line, "id", 0);
  String name = getStringKV(line, "name", "");

  if (name == "HELLO") { sendHello(); sendAck(id, "HELLO"); return; }
  if (name == "STATUS") { sendStatus(); sendAck(id, "STATUS"); return; }
  if (name == "PING") { sendAck(id, "PING"); return; }
  if (name == "CONFIG_INIT" || name == "INIT_FOC") {
    sendNack(id, name.c_str(), "POWER_CYCLE_REQUIRED");
    return;
  }

  if (name == "APPLY_PI") {
    CurrentPI pi = parsePI(line, effective_pi);
    String why;
    if (!validatePI(pi, why)) { sendNack(id, "APPLY_PI", why.c_str()); return; }
    ControlCommand command{};
    command.type = CommandType::APPLY_PI;
    command.id = id;
    command.pi = pi;
    queueControlCommand(command, "APPLY_PI");
    return;
  }

  if (name == "RUN_VOLTAGE") {
    VoltageRun cfg;
    cfg.uq_v = getFloatKV(line, "uq_v", cfg.uq_v);
    cfg.duration_ms = getUIntKV(line, "duration_ms", cfg.duration_ms);
    cfg.slew_v_s = getFloatKV(line, "slew_v_s", cfg.slew_v_s);
    cfg.common = parseCommon(line);
    String why;
    if (!validateVoltageRun(cfg, why)) { sendNack(id, "RUN_VOLTAGE", why.c_str()); return; }
    ControlCommand command{};
    command.type = CommandType::START_VOLTAGE;
    command.id = id;
    command.voltage = cfg;
    queueControlCommand(command, "RUN_VOLTAGE");
    return;
  }

  if (name == "RUN_VOLTAGE_BENCH") {
    VoltageBench cfg;
    cfg.uq_v = getFloatKV(line, "uq_v", cfg.uq_v);
    cfg.hold_ms = getUIntKV(line, "hold_ms", cfg.hold_ms);
    cfg.zero_ms = getUIntKV(line, "zero_ms", cfg.zero_ms);
    cfg.slew_v_s = getFloatKV(line, "slew_v_s", cfg.slew_v_s);
    cfg.common = parseCommon(line);
    String why;
    if (!validateVoltageBench(cfg, why)) { sendNack(id, "RUN_VOLTAGE_BENCH", why.c_str()); return; }
    ControlCommand command{};
    command.type = CommandType::START_VOLTAGE_BENCH;
    command.id = id;
    command.voltage_bench = cfg;
    queueControlCommand(command, "RUN_VOLTAGE_BENCH");
    return;
  }

  if (name == "RUN_CURRENT") {
    CurrentRun cfg;
    cfg.effort = getFloatKV(line, "effort", cfg.effort);
    cfg.iq_limit_a = getFloatKV(line, "iq_limit_a", cfg.iq_limit_a);
    cfg.duration_ms = getUIntKV(line, "duration_ms", cfg.duration_ms);
    cfg.slew_a_s = getFloatKV(line, "slew_a_s", cfg.slew_a_s);
    cfg.common = parseCommon(line);
    String why;
    if (!validateCurrentRun(cfg, why)) { sendNack(id, "RUN_CURRENT", why.c_str()); return; }
    ControlCommand command{};
    command.type = CommandType::START_CURRENT;
    command.id = id;
    command.current = cfg;
    queueControlCommand(command, "RUN_CURRENT");
    return;
  }

  if (name == "RUN_CURRENT_BENCH") {
    CurrentBench cfg;
    cfg.current_a = getFloatKV(line, "current_a", cfg.current_a);
    cfg.hold_ms = getUIntKV(line, "hold_ms", cfg.hold_ms);
    cfg.zero_ms = getUIntKV(line, "zero_ms", cfg.zero_ms);
    cfg.slew_a_s = getFloatKV(line, "slew_a_s", cfg.slew_a_s);
    cfg.common = parseCommon(line);
    String why;
    if (!validateCurrentBench(cfg, why)) { sendNack(id, "RUN_CURRENT_BENCH", why.c_str()); return; }
    ControlCommand command{};
    command.type = CommandType::START_CURRENT_BENCH;
    command.id = id;
    command.current_bench = cfg;
    queueControlCommand(command, "RUN_CURRENT_BENCH");
    return;
  }

  if (name == "STOP") {
    ControlCommand command{};
    command.type = CommandType::STOP;
    command.id = id;
    queueControlCommand(command, "STOP");
    return;
  }

  sendNack(id, name.c_str(), "UNKNOWN_COMMAND");
}

void communicationTask(void* argument) {
  (void)argument;
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  sendEvent("INFO", "RUNTIME_STARTED", "Voltage and current modes available");

  String rx_line;
  rx_line.reserve(420);
  uint32_t last_telemetry_ms = 0;

  for (;;) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\n') {
        rx_line.trim();
        if (rx_line.length()) handleRuntimeCommand(rx_line);
        rx_line = "";
      } else if (c != '\r') {
        if (rx_line.length() < 400) rx_line += c;
        else rx_line = "";
      }
    }

    ControlEvent event;
    while (xQueueReceive(event_queue, &event, 0) == pdTRUE) {
      sendControlEvent(event);
    }

    TelemetrySnapshot s = readSnapshot();
    if ((s.mode == RuntimeMode::VOLTAGE || s.mode == RuntimeMode::CURRENT)
        && millis() - last_telemetry_ms >= s.telemetry_ms) {
      last_telemetry_ms = millis();
      sendTelemetry(s);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

bool startRuntimeTasks() {
  command_queue = xQueueCreate(16, sizeof(ControlCommand));
  event_queue = xQueueCreate(16, sizeof(ControlEvent));
  if (command_queue == nullptr || event_queue == nullptr) return false;

  if (xTaskCreatePinnedToCore(
      focTask, "FOC_FAST", limits::FOC_STACK, nullptr, 4, &foc_task_handle, 1) != pdPASS) {
    return false;
  }

  if (xTaskCreatePinnedToCore(
      communicationTask, "COMM_SLOW", limits::COMM_STACK, nullptr, 1, &comm_task_handle, 0) != pdPASS) {
    return false;
  }

  esp_timer_create_args_t timer_args = {};
  timer_args.callback = &focTimerCallback;
  timer_args.arg = nullptr;
  timer_args.dispatch_method = ESP_TIMER_TASK;
  timer_args.name = "foc_tick";
  timer_args.skip_unhandled_events = true;

  if (esp_timer_create(&timer_args, &foc_timer) != ESP_OK) return false;
  if (esp_timer_start_periodic(foc_timer, init_cfg.foc_period_us) != ESP_OK) return false;

  runtime_started = true;
  return true;
}

bool initializeFOC() {
  hardOutputsOff();
  analogReadResolution(12);

  encoder_bus.begin(hw::SDA_M0, hw::SCL_M0, hw::I2C_HZ);
  sensor.init(&encoder_bus);

  configureMotorBeforeInit();

  if (!driver.init()) return false;
  driver.disable();
  hardOutputsOff();

  motor.linkSensor(&sensor);
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);
  motor.linkCurrentSense(&current_sense);

  current_sense.skip_align = false;
  if (!current_sense.init()) return false;
  driver.disable();
  hardOutputsOff();

  motor.useMonitoring(Serial);
  if (!motor.init()) return false;

  applyPIToMotor(init_cfg.pi);

  if (!motor.initFOC()) return false;

  sensor.update();
  angle_zero_internal_rad = motor.shaftAngle();
  motor.target = 0.0f;
  motor.current_sp = 0.0f;
  motor.disable();
  hardOutputsOff();

  runtime_mode = RuntimeMode::READY;
  active_test = TestKind::NONE;
  initialization_complete = true;

  TelemetrySnapshot initial;
  initial.mode = RuntimeMode::READY;
  initial.test = TestKind::NONE;
  initial.pi = effective_pi;
  writeSnapshot(initial);
  return true;
}

void handlePreinitCommand(const String& line) {
  if (!line.startsWith("CMD,")) return;

  uint32_t id = getUIntKV(line, "id", 0);
  String name = getStringKV(line, "name", "");

  if (name == "HELLO") { sendHello(); sendAck(id, "HELLO"); return; }
  if (name == "STATUS") { sendStatus(); sendAck(id, "STATUS"); return; }

  if (name == "CONFIG_INIT") {
    InitConfig candidate = init_cfg;
    candidate.voltage_limit_v = getFloatKV(line, "voltage_limit_v", candidate.voltage_limit_v);
    candidate.alignment_voltage_v = getFloatKV(line, "alignment_voltage_v", candidate.alignment_voltage_v);
    candidate.foc_period_us = getUIntKV(line, "foc_period_us", candidate.foc_period_us);
    candidate.modulation = getIntKV(line, "modulation", candidate.modulation);
    candidate.pi = parsePI(line, candidate.pi);

    String why;
    if (!validateInit(candidate, why)) { sendNack(id, "CONFIG_INIT", why.c_str()); return; }

    init_cfg = candidate;
    effective_pi = candidate.pi;
    sendAck(id, "CONFIG_INIT", "APPLIED");
    sendEffectiveConfig();
    return;
  }

  if (name == "INIT_FOC") {
    sendAck(id, "INIT_FOC", "STARTED");
    sendEvent("INFO", "INIT_EXCLUSIVE_BEGIN", "Runtime tasks do not exist yet");

    if (!initializeFOC()) {
      hardOutputsOff();
      Serial.print("DONE");
      printField("id", id);
      printField("name", "INIT_FOC");
      printField("result", "FAIL");
      printField("reason", "SIMPLEFOC_INIT_FAILED");
      Serial.println();
      return;
    }

    sendAlignment();
    sendEffectiveConfig();

    if (!startRuntimeTasks()) {
      Serial.print("DONE");
      printField("id", id);
      printField("name", "INIT_FOC");
      printField("result", "FAIL");
      printField("reason", "RUNTIME_TASK_START_FAILED");
      Serial.println();
      return;
    }

    Serial.print("DONE");
    printField("id", id);
    printField("name", "INIT_FOC");
    printField("result", "PASS");
    printField("reason", "READY");
    Serial.println();

    xTaskNotifyGive(comm_task_handle);
    return;
  }

  sendNack(id, name.c_str(), "INIT_FOC_FIRST");
}

void pollPreinitSerial() {
  while (Serial.available() && !runtime_started) {
    char c = (char)Serial.read();
    if (c == '\n') {
      preinit_rx_line.trim();
      if (preinit_rx_line.length()) handlePreinitCommand(preinit_rx_line);
      preinit_rx_line = "";
    } else if (c != '\r') {
      if (preinit_rx_line.length() < 400) preinit_rx_line += c;
      else preinit_rx_line = "";
    }
  }
}

void setup() {
  hardOutputsOff();
  Serial.begin(115200);
  preinit_rx_line.reserve(420);
  effective_pi = init_cfg.pi;
  delay(250);
  sendHello();
  sendStatus();
  sendEvent("INFO", "BOOT_SAFE", "Configure and initialize before testing");
}

void loop() {
  if (!runtime_started) {
    pollPreinitSerial();
    delay(1);
  } else {
    delay(1000);
  }
}
