#include <Arduino.h>
#include <SimpleFOC.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

/*
  MKS ESP32 FOC V1 + DFRobot FIT1036 (4015, 24V, 11 pole pairs)
  electrical motor characterisation utility - V4.

  SOURCE-OF-TRUTH HARDWARE MAPPING:
    Thesis_master(20260901-193111)/pc_uno_mks/firmware/
    MKS_UART_SLAVE_STEP1/MKS_UART_SLAVE_STEP1.ino

  PURPOSE
  -------
  Measure the motor electrical plant needed for SimpleFOC current-loop tuning:
    - phase resistance R
    - d-axis inductance Ld
    - q-axis inductance Lq
  and calculate (but DO NOT apply) current-loop P/I/Tf candidates.

  DESIGN RULES
  ------------
  1) Motor outputs remain physically disabled until the exact serial command "start".
  2) No encoder / I2C / initFOC() is used. Electrical R/L characterisation does not
     require rotor-position sensing and excluding it isolates the driver/current-sense
     path we actually want to measure.
  3) Current sense is explicitly aligned to the driver phases BEFORE R/L measurement,
     using the same SimpleFOC driverAlign() procedure normally called by initFOC().
  4) SimpleFOC documented sequence is respected:
       driver + current sense init
       -> motor.init()
       -> current-sense driver alignment
       -> characteriseMotor()
     No closed-loop FOC is started by this tool.
  5) Characterisation voltage is hard-limited in motor.voltage_limit to 3.0 V.
     The driver's supply/limit remains the real 24 V so centered PWM and current-sense
     alignment behave exactly as intended by SimpleFOC.
  6) The repeated voltage sweep is intentionally redundant (2.0, 2.5, 3.0 V up and
     then down) to reveal repeatability, voltage dependence and possible thermal drift.
  7) No result is written to flash and no tuning is applied to the thesis Master.

  BENCH ONLY:
    - exoskeleton NOT worn
    - cable unloaded/disconnected from the mechanism
    - shaft free to make small alignment movements
    - 24 V supply
    - if the PSU supports it, use a conservative current limit (~1.5 A)
*/

namespace hw {
constexpr int PWM_A = 32;
constexpr int PWM_B = 33;
constexpr int PWM_C = 25;
constexpr int ENABLE_M0 = 22;
constexpr int ENABLE_M1 = 12;
constexpr int CURRENT_A = 39;
constexpr int CURRENT_B = 36;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMP_GAIN = 50.0f;
constexpr int POLE_PAIRS = 11;
}

namespace cfg {
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr float SUPPLY_V = 24.0f;

// Kept equal to the current Master alignment setting.
constexpr float CURRENT_SENSE_ALIGN_V = 2.0f;

// Hard software cap used by characteriseMotor() through motor.voltage_limit.
constexpr float MAX_CHARACTERISATION_V = 3.0f;

// Ascending + descending sweep: each voltage is measured twice, separated in time.
constexpr float TEST_VOLTAGES_V[] = {2.0f, 2.5f, 3.0f, 3.0f, 2.5f, 2.0f};
constexpr size_t TEST_COUNT = sizeof(TEST_VOLTAGES_V) / sizeof(TEST_VOLTAGES_V[0]);
constexpr uint32_t BETWEEN_TEST_COOLDOWN_MS = 2000;

// Zero-current quality check after current-sense alignment.
constexpr size_t ZERO_CURRENT_SAMPLES = 600;
constexpr uint32_t ZERO_CURRENT_SAMPLE_US = 1000;

// Nominal Master loopFOC() target is 4 kHz. These are CALCULATED ONLY.
constexpr float BW_CANDIDATES_HZ[] = {100.0f, 150.0f, 200.0f, 300.0f, 400.0f};
constexpr size_t BW_COUNT = sizeof(BW_CANDIDATES_HZ) / sizeof(BW_CANDIDATES_HZ[0]);
constexpr float MASTER_NOMINAL_FOC_HZ = 4000.0f;

// DFRobot FIT1036 datasheet reference values. They are reported only for comparison;
// they are NOT substituted for measured values and do not decide pass/fail.
constexpr float SPEC_PHASE_R_OHM = 7.2f;
constexpr float SPEC_PHASE_L_H = 2.6e-3f;
}

BLDCDriver3PWM driver(hw::PWM_A, hw::PWM_B, hw::PWM_C, hw::ENABLE_M0);
BLDCMotor motor(hw::POLE_PAIRS);
InlineCurrentSense current_sense(hw::SHUNT_OHM, hw::AMP_GAIN,
                                 hw::CURRENT_A, hw::CURRENT_B);

namespace diag {

struct CharacterisationSample {
  bool ok;
  int rc;
  float voltage_v;
  float resistance_ohm;
  float ld_h;
  float lq_h;
};

struct CurrentNoiseStats {
  float mean_a;
  float mean_b;
  float std_a;
  float std_b;
};

CharacterisationSample samples[cfg::TEST_COUNT];
bool run_started = false;
bool run_finished = false;
bool driver_initialized = false;
bool motor_initialized = false;
int current_sense_align_rc = 0;

char input_buffer[16] = {0};
size_t input_length = 0;

void hardOutputsOff();
void safeMotorOff();
void printStage(const char* name);
void fail(const char* reason);
void processCommand();
void handleSerialInput();
void runCharacterisation();
CurrentNoiseStats measureZeroCurrentNoise();
float medianInPlace(float* values, size_t count);
float spreadPercent(const float* values, size_t count, float reference);
float deviationPercent(float value, float reference);
bool sampleIsFinitePositive(const CharacterisationSample& sample);
void printOneRun(size_t index);
void printTuningCandidate(float resistance_ohm, float ld_h, float lq_h,
                          float bandwidth_hz);
const char* alignmentMeaning(int rc);

void hardOutputsOff() {
  pinMode(hw::ENABLE_M0, OUTPUT);
  pinMode(hw::ENABLE_M1, OUTPUT);
  digitalWrite(hw::ENABLE_M0, LOW);
  digitalWrite(hw::ENABLE_M1, LOW);
}

void safeMotorOff() {
  if (motor_initialized) {
    motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
    delay(20);
    motor.disable();
    motor_initialized = false;
  } else if (driver_initialized) {
    driver.disable();
  }
  hardOutputsOff();
}

void printStage(const char* name) {
  Serial.print(F("STAGE="));
  Serial.println(name);
  Serial.flush();
}

void fail(const char* reason) {
  safeMotorOff();
  Serial.println();
  Serial.println(F("RESULT=FAILED"));
  Serial.print(F("REASON="));
  Serial.println(reason);
  Serial.print(F("CURRENT_SENSE_ALIGN_RC="));
  Serial.println(current_sense_align_rc);
  Serial.println(F("MOTOR_OUTPUT=DISABLED"));
  Serial.println(F("RESET_REQUIRED_TO_RETRY=YES"));
  Serial.flush();
  run_finished = true;
}

float medianInPlace(float* values, size_t count) {
  if (count == 0) return NAN;
  for (size_t i = 1; i < count; ++i) {
    const float key = values[i];
    size_t j = i;
    while (j > 0 && values[j - 1] > key) {
      values[j] = values[j - 1];
      --j;
    }
    values[j] = key;
  }
  if ((count & 1U) != 0U) return values[count / 2U];
  return 0.5f * (values[count / 2U - 1U] + values[count / 2U]);
}

float spreadPercent(const float* values, size_t count, float reference) {
  if (count == 0 || !isfinite(reference) || fabsf(reference) < 1.0e-12f) {
    return NAN;
  }
  float min_value = values[0];
  float max_value = values[0];
  for (size_t i = 1; i < count; ++i) {
    if (values[i] < min_value) min_value = values[i];
    if (values[i] > max_value) max_value = values[i];
  }
  return 100.0f * (max_value - min_value) / fabsf(reference);
}

float deviationPercent(float value, float reference) {
  if (!isfinite(value) || !isfinite(reference) || fabsf(reference) < 1.0e-12f) {
    return NAN;
  }
  return 100.0f * (value - reference) / reference;
}

bool sampleIsFinitePositive(const CharacterisationSample& sample) {
  return sample.ok &&
         isfinite(sample.resistance_ohm) && sample.resistance_ohm > 0.0f &&
         isfinite(sample.ld_h) && sample.ld_h > 0.0f &&
         isfinite(sample.lq_h) && sample.lq_h > 0.0f;
}

CurrentNoiseStats measureZeroCurrentNoise() {
  CurrentNoiseStats stats = {0.0f, 0.0f, 0.0f, 0.0f};
  double sum_a = 0.0;
  double sum_b = 0.0;
  double sumsq_a = 0.0;
  double sumsq_b = 0.0;

  motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
  delay(150);

  for (size_t i = 0; i < cfg::ZERO_CURRENT_SAMPLES; ++i) {
    const PhaseCurrent_s currents = current_sense.getPhaseCurrents();
    sum_a += currents.a;
    sum_b += currents.b;
    sumsq_a += static_cast<double>(currents.a) * currents.a;
    sumsq_b += static_cast<double>(currents.b) * currents.b;
    delayMicroseconds(cfg::ZERO_CURRENT_SAMPLE_US);
  }

  const double n = static_cast<double>(cfg::ZERO_CURRENT_SAMPLES);
  const double mean_a = sum_a / n;
  const double mean_b = sum_b / n;
  double variance_a = sumsq_a / n - mean_a * mean_a;
  double variance_b = sumsq_b / n - mean_b * mean_b;
  if (variance_a < 0.0) variance_a = 0.0;
  if (variance_b < 0.0) variance_b = 0.0;

  stats.mean_a = static_cast<float>(mean_a);
  stats.mean_b = static_cast<float>(mean_b);
  stats.std_a = static_cast<float>(sqrt(variance_a));
  stats.std_b = static_cast<float>(sqrt(variance_b));
  return stats;
}

const char* alignmentMeaning(int rc) {
  switch (rc) {
    case 1: return "OK_NO_CHANGE";
    case 2: return "OK_PINS_RECONFIGURED";
    case 3: return "OK_GAINS_INVERTED";
    case 4: return "OK_PINS_AND_GAINS_CHANGED";
    default: return "FAILED";
  }
}

void printOneRun(size_t index) {
  const CharacterisationSample& sample = samples[index];
  Serial.print(F("CHAR_RUN="));
  Serial.print(index + 1U);
  Serial.print('/');
  Serial.print(cfg::TEST_COUNT);
  Serial.print(F(" V="));
  Serial.print(sample.voltage_v, 2);
  Serial.print(F(" RC="));
  Serial.print(sample.rc);

  if (!sampleIsFinitePositive(sample)) {
    Serial.println(F(" STATUS=FAIL"));
    Serial.flush();
    return;
  }

  Serial.print(F(" R_ohm="));
  Serial.print(sample.resistance_ohm, 6);
  Serial.print(F(" Ld_mH="));
  Serial.print(sample.ld_h * 1000.0f, 6);
  Serial.print(F(" Lq_mH="));
  Serial.print(sample.lq_h * 1000.0f, 6);
  Serial.println(F(" STATUS=OK"));
  Serial.flush();
}

void printTuningCandidate(float resistance_ohm, float ld_h, float lq_h,
                          float bandwidth_hz) {
  const float omega_bw = _2PI * bandwidth_hz;
  const float p_q = lq_h * omega_bw;
  const float p_d = ld_h * omega_bw;
  const float i_qd = resistance_ohm * omega_bw;
  const float tf_s = 1.0f / (_2PI * 5.0f * bandwidth_hz);

  Serial.print(F("BW_HZ=")); Serial.print(bandwidth_hz, 1);
  Serial.print(F(" BW_PCT_OF_4KHZ="));
  Serial.print(100.0f * bandwidth_hz / cfg::MASTER_NOMINAL_FOC_HZ, 2);
  Serial.print(F(" Pq=")); Serial.print(p_q, 6);
  Serial.print(F(" Iq=")); Serial.print(i_qd, 3);
  Serial.print(F(" Pd=")); Serial.print(p_d, 6);
  Serial.print(F(" Id=")); Serial.print(i_qd, 3);
  Serial.print(F(" Tf_us=")); Serial.println(tf_s * 1.0e6f, 1);
}

void runCharacterisation() {
  Serial.println(F("RUNNING=YES"));
  Serial.flush();

  // Reset result storage explicitly in case this code is ever reused beyond one-shot.
  for (size_t i = 0; i < cfg::TEST_COUNT; ++i) {
    samples[i].ok = false;
    samples[i].rc = -1;
    samples[i].voltage_v = cfg::TEST_VOLTAGES_V[i];
    samples[i].resistance_ohm = NAN;
    samples[i].ld_h = NAN;
    samples[i].lq_h = NAN;
  }

  printStage("DRIVER_INIT");
  analogReadResolution(12);
  driver.voltage_power_supply = cfg::SUPPLY_V;
  // Keep the driver's real available range, as in the Master. The motor-level
  // characterisation cap below constrains the electrical test vector to <=3 V.
  driver.voltage_limit = cfg::SUPPLY_V;
  const int driver_rc = driver.init();
  if (driver_rc == 0) {
    fail("DRIVER_INIT_FAILED");
    return;
  }
  driver_initialized = true;
  driver.disable();
  hardOutputsOff();

  printStage("CURRENT_SENSE_INIT");
  motor.linkDriver(&driver);
  current_sense.linkDriver(&driver);
  const int cs_init_rc = current_sense.init();
  if (cs_init_rc == 0) {
    fail("CURRENT_SENSE_INIT_FAILED");
    return;
  }
  current_sense.skip_align = false;
  motor.linkCurrentSense(&current_sense);

  // Deliberately voltage mode: no current PI runs during R/L characterisation.
  motor.controller = MotionControlType::torque;
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.modulation_centered = 1;
  motor.voltage_limit = cfg::MAX_CHARACTERISATION_V;
  motor.voltage_sensor_align = cfg::CURRENT_SENSE_ALIGN_V;
  motor.target = 0.0f;
  motor.current_sp = 0.0f;

  printStage("MOTOR_INIT");
  const int motor_init_rc = motor.init();
  if (motor_init_rc == 0) {
    fail("MOTOR_INIT_FAILED");
    return;
  }
  motor_initialized = true;

  // This is the current-sense part of initFOC(), called explicitly because
  // characteriseMotor() needs trustworthy phase-current mapping/polarity, while
  // encoder/sensor FOC alignment is neither required nor wanted in this tool.
  printStage("CURRENT_SENSE_DRIVER_ALIGN");
  current_sense_align_rc = current_sense.driverAlign(
      cfg::CURRENT_SENSE_ALIGN_V, motor.modulation_centered != 0);
  motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
  delay(100);
  if (current_sense_align_rc <= 0) {
    fail("CURRENT_SENSE_DRIVER_ALIGN_FAILED");
    return;
  }

  printStage("ZERO_CURRENT_NOISE");
  const CurrentNoiseStats noise = measureZeroCurrentNoise();

  size_t successful_runs = 0;
  for (size_t i = 0; i < cfg::TEST_COUNT; ++i) {
    char stage_name[32];
    snprintf(stage_name, sizeof(stage_name), "CHARACTERISE_RUN_%u",
             static_cast<unsigned int>(i + 1U));
    printStage(stage_name);

    // Official SimpleFOC electrical characterisation. It internally constrains
    // this requested voltage to motor.voltage_limit (=3.0 V here).
    const int rc = motor.characteriseMotor(samples[i].voltage_v);
    samples[i].rc = rc;
    samples[i].ok = (rc == 0);

    if (samples[i].ok) {
      samples[i].resistance_ohm = motor.phase_resistance;
      samples[i].ld_h = motor.axis_inductance.d;
      samples[i].lq_h = motor.axis_inductance.q;
      if (sampleIsFinitePositive(samples[i])) {
        ++successful_runs;
      } else {
        samples[i].ok = false;
      }
    }

    // One useful line is emitted immediately so a later runtime fault cannot
    // destroy already collected measurements.
    printOneRun(i);

    motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
    delay(cfg::BETWEEN_TEST_COOLDOWN_MS);
  }

  printStage("OUTPUT_DISABLE");
  safeMotorOff();

  if (successful_runs < 3U) {
    Serial.println();
    Serial.println(F("RESULT=FAILED"));
    Serial.print(F("REASON=INSUFFICIENT_VALID_CHARACTERISATIONS "));
    Serial.print(successful_runs);
    Serial.print('/');
    Serial.println(cfg::TEST_COUNT);
    Serial.print(F("CURRENT_SENSE_ALIGN_RC=")); Serial.println(current_sense_align_rc);
    Serial.print(F("CURRENT_SENSE_ALIGN=")); Serial.println(alignmentMeaning(current_sense_align_rc));
    Serial.println(F("MOTOR_OUTPUT=DISABLED"));
    Serial.println(F("RESET_REQUIRED_TO_RETRY=YES"));
    Serial.flush();
    run_finished = true;
    return;
  }

  float r_values[cfg::TEST_COUNT];
  float ld_values[cfg::TEST_COUNT];
  float lq_values[cfg::TEST_COUNT];
  size_t valid_count = 0;

  for (size_t i = 0; i < cfg::TEST_COUNT; ++i) {
    if (!sampleIsFinitePositive(samples[i])) continue;
    r_values[valid_count] = samples[i].resistance_ohm;
    ld_values[valid_count] = samples[i].ld_h;
    lq_values[valid_count] = samples[i].lq_h;
    ++valid_count;
  }

  float r_sorted[cfg::TEST_COUNT];
  float ld_sorted[cfg::TEST_COUNT];
  float lq_sorted[cfg::TEST_COUNT];
  memcpy(r_sorted, r_values, valid_count * sizeof(float));
  memcpy(ld_sorted, ld_values, valid_count * sizeof(float));
  memcpy(lq_sorted, lq_values, valid_count * sizeof(float));

  const float r_median = medianInPlace(r_sorted, valid_count);
  const float ld_median = medianInPlace(ld_sorted, valid_count);
  const float lq_median = medianInPlace(lq_sorted, valid_count);
  const float r_spread = spreadPercent(r_values, valid_count, r_median);
  const float ld_spread = spreadPercent(ld_values, valid_count, ld_median);
  const float lq_spread = spreadPercent(lq_values, valid_count, lq_median);

  const float tau_d_s = ld_median / r_median;
  const float tau_q_s = lq_median / r_median;
  const float plant_pole_d_hz = r_median / (_2PI * ld_median);
  const float plant_pole_q_hz = r_median / (_2PI * lq_median);

  Serial.println();
  Serial.println(F("RESULT=OK"));
  Serial.println(F("MOTOR_OUTPUT=DISABLED"));
  Serial.println(F("ENCODER_USED_FOR_CHARACTERISATION=NO"));

  Serial.print(F("CURRENT_SENSE_ALIGN_RC=")); Serial.println(current_sense_align_rc);
  Serial.print(F("CURRENT_SENSE_ALIGN=")); Serial.println(alignmentMeaning(current_sense_align_rc));
  Serial.print(F("CURRENT_SENSE_PIN_A_AFTER_ALIGN=")); Serial.println(current_sense.pinA);
  Serial.print(F("CURRENT_SENSE_PIN_B_AFTER_ALIGN=")); Serial.println(current_sense.pinB);

  Serial.print(F("ZERO_CURRENT_MEAN_A_mA=")); Serial.println(noise.mean_a * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_STD_A_mA=")); Serial.println(noise.std_a * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_MEAN_B_mA=")); Serial.println(noise.mean_b * 1000.0f, 3);
  Serial.print(F("ZERO_CURRENT_STD_B_mA=")); Serial.println(noise.std_b * 1000.0f, 3);

  Serial.print(F("SUCCESSFUL_RUNS=")); Serial.print(valid_count); Serial.print('/'); Serial.println(cfg::TEST_COUNT);
  Serial.print(F("R_PHASE_MEDIAN_OHM=")); Serial.println(r_median, 6);
  Serial.print(F("LD_MEDIAN_mH=")); Serial.println(ld_median * 1000.0f, 6);
  Serial.print(F("LQ_MEDIAN_mH=")); Serial.println(lq_median * 1000.0f, 6);
  Serial.print(F("R_SPREAD_PCT=")); Serial.println(r_spread, 2);
  Serial.print(F("LD_SPREAD_PCT=")); Serial.println(ld_spread, 2);
  Serial.print(F("LQ_SPREAD_PCT=")); Serial.println(lq_spread, 2);

  Serial.print(F("ELECTRICAL_TAU_D_us=")); Serial.println(tau_d_s * 1.0e6f, 1);
  Serial.print(F("ELECTRICAL_TAU_Q_us=")); Serial.println(tau_q_s * 1.0e6f, 1);
  Serial.print(F("PLANT_POLE_D_HZ=")); Serial.println(plant_pole_d_hz, 2);
  Serial.print(F("PLANT_POLE_Q_HZ=")); Serial.println(plant_pole_q_hz, 2);

  Serial.println(F("DFROBOT_FIT1036_DATASHEET_REFERENCE_BEGIN"));
  Serial.print(F("SPEC_PHASE_R_OHM=")); Serial.println(cfg::SPEC_PHASE_R_OHM, 3);
  Serial.print(F("SPEC_PHASE_L_mH=")); Serial.println(cfg::SPEC_PHASE_L_H * 1000.0f, 3);
  Serial.print(F("MEASURED_R_DEVIATION_FROM_SPEC_PCT="));
  Serial.println(deviationPercent(r_median, cfg::SPEC_PHASE_R_OHM), 2);
  Serial.print(F("MEASURED_LD_DEVIATION_FROM_SPEC_PCT="));
  Serial.println(deviationPercent(ld_median, cfg::SPEC_PHASE_L_H), 2);
  Serial.print(F("MEASURED_LQ_DEVIATION_FROM_SPEC_PCT="));
  Serial.println(deviationPercent(lq_median, cfg::SPEC_PHASE_L_H), 2);
  Serial.println(F("DFROBOT_FIT1036_DATASHEET_REFERENCE_END"));

  Serial.println(F("MASTER_4KHZ_TUNING_CANDIDATES_BEGIN"));
  for (size_t i = 0; i < cfg::BW_COUNT; ++i) {
    printTuningCandidate(r_median, ld_median, lq_median,
                         cfg::BW_CANDIDATES_HZ[i]);
  }
  Serial.println(F("MASTER_4KHZ_TUNING_CANDIDATES_END"));
  Serial.println(F("TUNING_APPLIED=NO"));
  Serial.println(F("SEND_COMPLETE_RESULT_BLOCK_FOR_REVIEW=YES"));
  Serial.println(F("RESET_REQUIRED_TO_REPEAT=YES"));
  Serial.flush();

  run_finished = true;
}

void processCommand() {
  input_buffer[input_length] = '\0';

  // Trim only spaces/tabs; CR/LF are handled by the parser itself.
  size_t first = 0;
  while (first < input_length &&
         (input_buffer[first] == ' ' || input_buffer[first] == '\t')) {
    ++first;
  }
  size_t last = input_length;
  while (last > first &&
         (input_buffer[last - 1U] == ' ' || input_buffer[last - 1U] == '\t')) {
    --last;
  }

  const size_t command_length = last - first;
  bool is_start = (command_length == 5U);
  const char expected[6] = "start";
  if (is_start) {
    for (size_t i = 0; i < 5U; ++i) {
      char c = input_buffer[first + i];
      if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
      if (c != expected[i]) {
        is_start = false;
        break;
      }
    }
  }

  input_length = 0;
  input_buffer[0] = '\0';

  if (!is_start) return;

  if (run_finished) {
    Serial.println(F("RESET_REQUIRED_TO_REPEAT=YES"));
    return;
  }
  if (run_started) return;

  run_started = true;
  runCharacterisation();
}

void handleSerialInput() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());

    // Accept CR, LF or CRLF. Empty second terminator in CRLF is harmless.
    if (c == '\r' || c == '\n') {
      if (input_length > 0U) processCommand();
      continue;
    }

    if (input_length < sizeof(input_buffer) - 1U) {
      input_buffer[input_length++] = c;
      input_buffer[input_length] = '\0';
    } else {
      // Deterministic overflow handling: discard the overlong command.
      input_length = 0;
      input_buffer[0] = '\0';
    }
  }
}

}  // namespace diag

void setup() {
  diag::hardOutputsOff();
  Serial.begin(cfg::SERIAL_BAUD);
  delay(300);
  Serial.println(F("MKS_4015_CHARACTERISATION_V4_READY"));
  Serial.println(F("TYPE=start"));
}

void loop() {
  diag::handleSerialInput();
  delay(1);
}
