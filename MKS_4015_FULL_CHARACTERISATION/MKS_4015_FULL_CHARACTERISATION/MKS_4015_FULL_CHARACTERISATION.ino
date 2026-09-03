#include <Arduino.h>
#include <SimpleFOC.h>
#include <Wire.h>
#include <math.h>

/*
  MKS ESP32 FOC V1 + DFRobot 4015 motor characterisation utility (v2).

  Baseline hardware mapping copied from:
    Thesis_master(20260901-193111)/pc_uno_mks/firmware/
    MKS_UART_SLAVE_STEP1/MKS_UART_SLAVE_STEP1.ino

  IMPORTANT FIXES VS v1:
    - Follows SimpleFOC documented order:
        driver/current-sense init -> motor.init() -> characteriseMotor()
      No initFOC() is run before electrical characterisation.
    - The encoder is checked independently but is NOT linked into the motor
      during R/L measurement. SimpleFOC only requires current sensing for
      characteriseMotor(), and this removes sensor-direction/alignment state
      from the electrical measurement.
    - Early failures no longer call driver.disable() before driver.init().
    - Compact STAGE= markers show exactly where any future crash occurs.
    - Serial parser accepts CR, LF, or CRLF endings.
    - Every successful characterisation result is printed immediately, so a
      later failure cannot erase already collected R/L measurements.

  Purpose:
    - Wait for serial command: start
    - Keep motor outputs disabled until command is received
    - Verify AS5600 presence/magnet status
    - Initialise exact MKS driver + inline current sensing
    - Run repeated SimpleFOC motor characterisations at several conservative
      voltages
    - Report R, Ld, Lq, repeatability, current-sense zero noise, and calculated
      current-loop tuning candidates for the Master 4 kHz FOC runtime

  This sketch DOES NOT modify the thesis Master firmware or store tuning.
  It is a one-shot diagnostic. Reset/power-cycle to run it again.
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
constexpr uint8_t AS5600_ADDRESS = 0x36;
}

namespace cfg {
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr float SUPPLY_V = 24.0f;

// Characterisation applies its own explicit test voltages below.
constexpr float CHARACTERISATION_VOLTAGE_LIMIT_V = 4.0f;
constexpr float CURRENT_LIMIT_A = 1.5f;

// Repeated tests at three voltages. This is deliberately redundant: we want
// repeatability evidence, not one lucky R/L estimate.
constexpr float TEST_VOLTAGES_V[] = {2.0f, 2.0f, 2.5f, 2.5f, 3.0f, 3.0f};
constexpr size_t TEST_COUNT = sizeof(TEST_VOLTAGES_V) / sizeof(TEST_VOLTAGES_V[0]);
constexpr uint32_t BETWEEN_TEST_COOLDOWN_MS = 1500;

// Candidate current-loop bandwidths for the nominal 4 kHz Master loopFOC().
// These are calculated only; none is applied by this diagnostic.
constexpr float BW_CANDIDATES_HZ[] = {100.0f, 150.0f, 200.0f, 300.0f};
constexpr size_t BW_COUNT = sizeof(BW_CANDIDATES_HZ) / sizeof(BW_CANDIDATES_HZ[0]);

constexpr size_t ZERO_CURRENT_SAMPLES = 500;
constexpr uint32_t ZERO_CURRENT_SAMPLE_US = 1000;
}

TwoWire encoder_bus(0);
MagneticSensorI2C sensor(AS5600_I2C);
BLDCDriver3PWM driver(hw::PWM_A, hw::PWM_B, hw::PWM_C, hw::ENABLE_M0);
BLDCMotor motor(hw::POLE_PAIRS);
InlineCurrentSense current_sense(hw::SHUNT_OHM, hw::AMP_GAIN,
                                 hw::CURRENT_A, hw::CURRENT_B);

struct CharacterisationSample {
  bool ok = false;
  int rc = -1;
  float voltage_v = 0.0f;
  float resistance_ohm = NAN;
  float ld_h = NAN;
  float lq_h = NAN;
};

struct CurrentNoiseStats {
  float mean_a = 0.0f;
  float mean_b = 0.0f;
  float std_a = 0.0f;
  float std_b = 0.0f;
};

CharacterisationSample samples[cfg::TEST_COUNT];
bool run_started = false;
bool run_finished = false;
bool driver_ready = false;
bool motor_ready = false;
String input_line;

void hardOutputsOff() {
  pinMode(hw::ENABLE_M0, OUTPUT);
  pinMode(hw::ENABLE_M1, OUTPUT);
  digitalWrite(hw::ENABLE_M0, LOW);
  digitalWrite(hw::ENABLE_M1, LOW);
}

void stage(const __FlashStringHelper* name) {
  Serial.print(F("STAGE="));
  Serial.println(name);
  Serial.flush();
}

bool readAs5600Status(uint8_t& status) {
  encoder_bus.beginTransmission(hw::AS5600_ADDRESS);
  encoder_bus.write(0x0B);
  if (encoder_bus.endTransmission(false) != 0) return false;
  if (encoder_bus.requestFrom(static_cast<int>(hw::AS5600_ADDRESS), 1) != 1) {
    return false;
  }
  status = static_cast<uint8_t>(encoder_bus.read());
  return true;
}

void safeMotorOff() {
  // Never touch uninitialised driver internals on an early failure.
  if (motor_ready) {
    motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
    delay(20);
    motor.disable();
    motor_ready = false;
  } else if (driver_ready) {
    driver.disable();
  }
  hardOutputsOff();
}

float medianOf(float* values, size_t count) {
  for (size_t i = 1; i < count; ++i) {
    const float key = values[i];
    size_t j = i;
    while (j > 0 && values[j - 1] > key) {
      values[j] = values[j - 1];
      --j;
    }
    values[j] = key;
  }
  if (count == 0) return NAN;
  if (count & 1U) return values[count / 2];
  return 0.5f * (values[count / 2 - 1] + values[count / 2]);
}

float spreadPercent(const float* values, size_t count, float reference) {
  if (count == 0 || !isfinite(reference) || fabsf(reference) < 1e-12f) return NAN;
  float min_v = values[0];
  float max_v = values[0];
  for (size_t i = 1; i < count; ++i) {
    min_v = min(min_v, values[i]);
    max_v = max(max_v, values[i]);
  }
  return 100.0f * (max_v - min_v) / fabsf(reference);
}

CurrentNoiseStats measureZeroCurrentNoise() {
  CurrentNoiseStats stats;
  double sum_a = 0.0;
  double sum_b = 0.0;
  double sumsq_a = 0.0;
  double sumsq_b = 0.0;

  // Motor is enabled but commanded to zero voltage here.
  motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
  delay(100);

  for (size_t i = 0; i < cfg::ZERO_CURRENT_SAMPLES; ++i) {
    const PhaseCurrent_s c = current_sense.getPhaseCurrents();
    sum_a += c.a;
    sum_b += c.b;
    sumsq_a += static_cast<double>(c.a) * c.a;
    sumsq_b += static_cast<double>(c.b) * c.b;
    delayMicroseconds(cfg::ZERO_CURRENT_SAMPLE_US);
  }

  const double n = static_cast<double>(cfg::ZERO_CURRENT_SAMPLES);
  const double mean_a = sum_a / n;
  const double mean_b = sum_b / n;
  const double var_a = max(0.0, sumsq_a / n - mean_a * mean_a);
  const double var_b = max(0.0, sumsq_b / n - mean_b * mean_b);
  stats.mean_a = static_cast<float>(mean_a);
  stats.mean_b = static_cast<float>(mean_b);
  stats.std_a = static_cast<float>(sqrt(var_a));
  stats.std_b = static_cast<float>(sqrt(var_b));
  return stats;
}

void printFailure(const __FlashStringHelper* reason) {
  safeMotorOff();
  Serial.println();
  Serial.println(F("RESULT=FAILED"));
  Serial.print(F("REASON="));
  Serial.println(reason);
  Serial.println(F("MOTOR_OUTPUT=DISABLED"));
  Serial.println(F("LAST_STAGE_IS_THE_CRASH/FAILURE_LOCALISER=YES"));
  Serial.println(F("RESET_REQUIRED_TO_RETRY=YES"));
  Serial.flush();
  run_finished = true;
}

void printTuningCandidate(float resistance_ohm, float ld_h, float lq_h,
                          float bw_hz) {
  const float omega = _2PI * bw_hz;
  const float p_q = lq_h * omega;
  const float p_d = ld_h * omega;
  const float i_qd = resistance_ohm * omega;
  const float tf_s = 1.0f / (_2PI * bw_hz * 5.0f);

  Serial.print(F("BW_HZ="));
  Serial.print(bw_hz, 1);
  Serial.print(F(" Pq="));
  Serial.print(p_q, 6);
  Serial.print(F(" Iq="));
  Serial.print(i_qd, 3);
  Serial.print(F(" Pd="));
  Serial.print(p_d, 6);
  Serial.print(F(" Id="));
  Serial.print(i_qd, 3);
  Serial.print(F(" Tf_us="));
  Serial.println(tf_s * 1.0e6f, 1);
}

void printImmediateRunResult(size_t i) {
  Serial.print(F("CHAR_RUN="));
  Serial.print(i + 1);
  Serial.print('/');
  Serial.print(cfg::TEST_COUNT);
  Serial.print(F(" V="));
  Serial.print(samples[i].voltage_v, 2);
  Serial.print(F(" RC="));
  Serial.print(samples[i].rc);
  if (!samples[i].ok) {
    Serial.println(F(" STATUS=FAIL"));
    Serial.flush();
    return;
  }
  Serial.print(F(" R_ohm="));
  Serial.print(samples[i].resistance_ohm, 6);
  Serial.print(F(" Ld_mH="));
  Serial.print(samples[i].ld_h * 1000.0f, 6);
  Serial.print(F(" Lq_mH="));
  Serial.print(samples[i].lq_h * 1000.0f, 6);
  Serial.println(F(" STATUS=OK"));
  Serial.flush();
}

void runCharacterisation() {
  Serial.println(F("RUNNING=YES"));
  Serial.flush();

  // 1) Independent encoder sanity check. The encoder is intentionally not
  // linked to the motor for R/L characterisation.
  stage(F("I2C_AS5600_CHECK"));
  encoder_bus.begin(hw::SDA_M0, hw::SCL_M0, hw::I2C_HZ);
  uint8_t as5600_status = 0;
  if (!readAs5600Status(as5600_status)) {
    printFailure(F("AS5600_NOT_RESPONDING"));
    return;
  }
  const bool magnet_detected = (as5600_status & 0x20U) != 0;
  const bool magnet_too_weak = (as5600_status & 0x10U) != 0;
  const bool magnet_too_strong = (as5600_status & 0x08U) != 0;
  if (!magnet_detected || magnet_too_weak || magnet_too_strong) {
    printFailure(F("AS5600_MAGNET_STATUS_NOT_OK"));
    return;
  }
  sensor.init(&encoder_bus);

  // 2) Initialise the exact MKS driver.
  stage(F("DRIVER_INIT"));
  analogReadResolution(12);
  driver.voltage_power_supply = cfg::SUPPLY_V;
  driver.voltage_limit = cfg::CHARACTERISATION_VOLTAGE_LIMIT_V;
  if (!driver.init()) {
    printFailure(F("DRIVER_INIT_FAILED"));
    return;
  }
  driver_ready = true;
  driver.disable();
  hardOutputsOff();

  // 3) Link driver/current sense before init, matching SimpleFOC examples.
  stage(F("CURRENT_SENSE_INIT"));
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);
  if (!current_sense.init()) {
    printFailure(F("CURRENT_SENSE_INIT_FAILED"));
    return;
  }
  motor.linkCurrentSense(&current_sense);

  // IMPORTANT: do not link the encoder here. characteriseMotor() only needs
  // current sensing, and keeping the sensor out avoids uninitialised FOC
  // direction/zero-angle state before initFOC().
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.voltage_limit = cfg::CHARACTERISATION_VOLTAGE_LIMIT_V;
  motor.current_limit = cfg::CURRENT_LIMIT_A;
  motor.target = 0.0f;

  // 4) Official documented order: motor.init() first, characterise before
  // motor.initFOC(). motor.init() enables the driver/current sense.
  stage(F("MOTOR_INIT"));
  if (!motor.init()) {
    printFailure(F("MOTOR_INIT_FAILED"));
    return;
  }
  motor_ready = true;

  stage(F("ZERO_CURRENT_NOISE"));
  const CurrentNoiseStats noise = measureZeroCurrentNoise();

  // 5) Repeated built-in SimpleFOC R/L characterisation.
  size_t success_count = 0;
  for (size_t i = 0; i < cfg::TEST_COUNT; ++i) {
    samples[i].voltage_v = cfg::TEST_VOLTAGES_V[i];

    Serial.print(F("STAGE=CHARACTERISE_RUN_"));
    Serial.println(i + 1);
    Serial.flush();

    const int rc = motor.characteriseMotor(cfg::TEST_VOLTAGES_V[i]);
    samples[i].rc = rc;
    samples[i].ok = (rc == 0);
    if (samples[i].ok) {
      samples[i].resistance_ohm = motor.phase_resistance;
      samples[i].ld_h = motor.axis_inductance.d;
      samples[i].lq_h = motor.axis_inductance.q;
      ++success_count;
    }

    // Persist each result to the terminal immediately.
    printImmediateRunResult(i);

    motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
    delay(cfg::BETWEEN_TEST_COOLDOWN_MS);
  }

  stage(F("OUTPUT_DISABLE"));
  safeMotorOff();

  if (success_count < 3) {
    Serial.println();
    Serial.println(F("RESULT=FAILED"));
    Serial.print(F("REASON=INSUFFICIENT_SUCCESSFUL_CHARACTERISATIONS "));
    Serial.print(success_count);
    Serial.print('/');
    Serial.println(cfg::TEST_COUNT);
    Serial.println(F("MOTOR_OUTPUT=DISABLED"));
    Serial.println(F("RESET_REQUIRED_TO_RETRY=YES"));
    Serial.flush();
    run_finished = true;
    return;
  }

  float r_values[cfg::TEST_COUNT];
  float ld_values[cfg::TEST_COUNT];
  float lq_values[cfg::TEST_COUNT];
  size_t k = 0;
  for (size_t i = 0; i < cfg::TEST_COUNT; ++i) {
    if (!samples[i].ok) continue;
    r_values[k] = samples[i].resistance_ohm;
    ld_values[k] = samples[i].ld_h;
    lq_values[k] = samples[i].lq_h;
    ++k;
  }

  float r_sorted[cfg::TEST_COUNT];
  float ld_sorted[cfg::TEST_COUNT];
  float lq_sorted[cfg::TEST_COUNT];
  memcpy(r_sorted, r_values, k * sizeof(float));
  memcpy(ld_sorted, ld_values, k * sizeof(float));
  memcpy(lq_sorted, lq_values, k * sizeof(float));

  const float r_median = medianOf(r_sorted, k);
  const float ld_median = medianOf(ld_sorted, k);
  const float lq_median = medianOf(lq_sorted, k);
  const float r_spread = spreadPercent(r_values, k, r_median);
  const float ld_spread = spreadPercent(ld_values, k, ld_median);
  const float lq_spread = spreadPercent(lq_values, k, lq_median);

  // 6) Final compact result block.
  Serial.println();
  Serial.println(F("RESULT=OK"));
  Serial.println(F("MOTOR_OUTPUT=DISABLED"));
  Serial.print(F("AS5600_STATUS_HEX=0x"));
  if (as5600_status < 0x10) Serial.print('0');
  Serial.println(as5600_status, HEX);

  Serial.print(F("ZERO_CURRENT_MEAN_A_mA=")); Serial.println(noise.mean_a * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_STD_A_mA=")); Serial.println(noise.std_a * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_MEAN_B_mA=")); Serial.println(noise.mean_b * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_STD_B_mA=")); Serial.println(noise.std_b * 1000.0f, 3);

  Serial.print(F("SUCCESSFUL_RUNS="));
  Serial.print(success_count);
  Serial.print('/');
  Serial.println(cfg::TEST_COUNT);
  Serial.print(F("R_PHASE_MEDIAN_OHM=")); Serial.println(r_median, 6);
  Serial.print(F("LD_MEDIAN_mH=")); Serial.println(ld_median * 1000.0f, 6);
  Serial.print(F("LQ_MEDIAN_mH=")); Serial.println(lq_median * 1000.0f, 6);
  Serial.print(F("R_SPREAD_PCT=")); Serial.println(r_spread, 2);
  Serial.print(F("LD_SPREAD_PCT=")); Serial.println(ld_spread, 2);
  Serial.print(F("LQ_SPREAD_PCT=")); Serial.println(lq_spread, 2);

  Serial.println(F("MASTER_4KHZ_TUNING_CANDIDATES_BEGIN"));
  for (size_t i = 0; i < cfg::BW_COUNT; ++i) {
    printTuningCandidate(r_median, ld_median, lq_median,
                         cfg::BW_CANDIDATES_HZ[i]);
  }
  Serial.println(F("MASTER_4KHZ_TUNING_CANDIDATES_END"));
  Serial.println(F("SEND_THIS_COMPLETE_RESULT_BLOCK_FOR_REVIEW=YES"));
  Serial.println(F("RESET_REQUIRED_TO_REPEAT=YES"));
  Serial.flush();

  run_finished = true;
}

void processInputLine() {
  input_line.trim();
  input_line.toLowerCase();
  if (input_line.length() == 0) return;

  if (!run_started && input_line == "start") {
    run_started = true;
    input_line = "";
    runCharacterisation();
    return;
  }

  if (run_finished && input_line == "start") {
    Serial.println(F("RESET_REQUIRED_TO_REPEAT=YES"));
  }
  input_line = "";
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());

    // Accept LF, CR, or CRLF as Enter.
    if (c == '\r' || c == '\n') {
      processInputLine();
      continue;
    }

    if (input_line.length() < 32) input_line += c;
  }
}

void setup() {
  hardOutputsOff();
  Serial.begin(cfg::SERIAL_BAUD);
  delay(300);
  Serial.println(F("MKS_4015_CHARACTERISATION_V2_READY"));
  Serial.println(F("TYPE=start"));
}

void loop() {
  handleSerialInput();
  delay(1);
}
