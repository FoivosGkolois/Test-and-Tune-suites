#include <Arduino.h>
#include <SimpleFOC.h>

#include "suite_common.h"

using namespace mks_suite;

namespace {
constexpr char STAGE[] = "CURRENT_ZERO";
constexpr int M0_PWM_A = 32;
constexpr int M0_PWM_B = 33;
constexpr int M0_PWM_C = 25;
constexpr int M0_ENABLE = 22;
constexpr int M1_ENABLE = 12;
constexpr int CURRENT_A_PIN = 39;
constexpr int CURRENT_B_PIN = 36;
constexpr float SUPPLY_VOLTAGE_V = 12.0f;
constexpr float SHUNT_OHM = 0.01f;
constexpr float AMPLIFIER_GAIN = 50.0f;

BLDCDriver3PWM driver(M0_PWM_A, M0_PWM_B, M0_PWM_C, M0_ENABLE);
InlineCurrentSense current_sense(SHUNT_OHM, AMPLIFIER_GAIN, CURRENT_A_PIN, CURRENT_B_PIN);
LineReader line_reader;
bool telemetry_enabled = false;
bool current_sense_ready = false;
bool estop_latched = false;
const char* fault_code = "NONE";
uint32_t last_telemetry_ms = 0;
uint32_t sample_index = 0;

const char* stateName() {
  if (estop_latched) return "ESTOP";
  return current_sense_ready ? "READY" : "INIT_FAILED";
}

void processCommand(ParsedCommand& cmd) {
  if (strcmp(cmd.verb, "HELLO") == 0) {
    sendHello(STAGE, "PASSIVE;CURRENT_ZERO;NO_MOTOR_OUTPUT");
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STATUS") == 0) {
    char detail[128];
    snprintf(detail, sizeof(detail), "adc=39;36;shunt=0.01;gain=50;offset_a=%.6f;offset_b=%.6f",
             current_sense.offset_ia, current_sense.offset_ib);
    sendStatus(STAGE, stateName(), false, false, fault_code, detail);
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "START_TELEM") == 0) {
    telemetry_enabled = true;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "STOP_TELEM") == 0) {
    telemetry_enabled = false;
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "PING") == 0) {
    sendAck(cmd.id, cmd.verb);
  } else if (strcmp(cmd.verb, "ESTOP") == 0) {
    driver.disable();
    estop_latched = true;
    sendAck(cmd.id, cmd.verb, "LATCHED_UNTIL_REBOOT");
  } else if (strcmp(cmd.verb, "DISABLE") == 0) {
    driver.disable();
    sendAck(cmd.id, cmd.verb, "OUTPUT_DISABLED");
  } else {
    sendNack(cmd.id, "UNSUPPORTED_IN_CURRENT_ZERO_STAGE");
  }
}

void publishTelemetry() {
  PhaseCurrent_s phase = {NAN, NAN, NAN};
  if (current_sense_ready) {
    phase = current_sense.getPhaseCurrents();
  }
  TelemetryFrame frame;
  frame.stage = STAGE;
  frame.sample_index = sample_index++;
  frame.timestamp_ms = millis();
  frame.state = stateName();
  frame.adc_a_raw = analogRead(CURRENT_A_PIN);
  frame.adc_b_raw = analogRead(CURRENT_B_PIN);
  frame.ia_A = phase.a;
  frame.ib_A = phase.b;
  frame.ic_A = phase.c;
  frame.fault = fault_code;
  sendTelemetry(frame);
}
}  // namespace

void setup() {
  pinMode(M0_ENABLE, OUTPUT);
  pinMode(M1_ENABLE, OUTPUT);
  digitalWrite(M0_ENABLE, LOW);
  digitalWrite(M1_ENABLE, LOW);
  analogReadResolution(12);

  Serial.begin(SERIAL_BAUD);
  delay(300);

  driver.voltage_power_supply = SUPPLY_VOLTAGE_V;
  driver.voltage_limit = 1.0f;
  if (!driver.init()) {
    fault_code = "DRIVER_INIT";
  } else {
    driver.disable();
    current_sense.linkDriver(&driver);
    current_sense_ready = current_sense.init() != 0;
    if (!current_sense_ready) fault_code = "CURRENT_SENSE_INIT";
  }
  driver.disable();

  sendHello(STAGE, "PASSIVE;CURRENT_ZERO;NO_MOTOR_OUTPUT");
  sendEvent("INFO", "BOOT_SAFE", "M0_ENABLE=LOW;M1_ENABLE=LOW");
}

void loop() {
  driver.disable();

  char* line = nullptr;
  while (line_reader.poll(Serial, line)) {
    ParsedCommand cmd;
    if (parseCommand(line, cmd)) processCommand(cmd);
    else sendEvent("WARN", "BAD_COMMAND");
  }
  if (line_reader.takeOverflowFlag()) sendEvent("WARN", "RX_OVERFLOW");

  const uint32_t now = millis();
  if (telemetry_enabled && now - last_telemetry_ms >= TELEMETRY_PERIOD_MS) {
    last_telemetry_ms = now;
    publishTelemetry();
  }
}
