#include "command_parser.h"

#include "assistance_decision.h"
#include "full_runtime_observability.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace exo {
namespace {

constexpr size_t COMMAND_BUFFER_SIZE = 128;
char command_buffer[COMMAND_BUFFER_SIZE] = {};
size_t command_index = 0;

struct ParameterUpdateResult {
  bool known = false;
  bool applied = false;
};

bool parseBoolToken(const char* token, bool& ok) {
  ok = true;
  if (strcmp(token, "1") == 0 || strcmp(token, "true") == 0 || strcmp(token, "TRUE") == 0) {
    return true;
  }
  if (strcmp(token, "0") == 0 || strcmp(token, "false") == 0 || strcmp(token, "FALSE") == 0) {
    return false;
  }
  ok = false;
  return false;
}

bool tokenFullyConsumed(const char* token, char* end_ptr) {
  if (token == nullptr || end_ptr == nullptr || end_ptr == token) {
    return false;
  }
  while (*end_ptr != '\0') {
    if (!isspace(static_cast<unsigned char>(*end_ptr))) {
      return false;
    }
    ++end_ptr;
  }
  return true;
}

bool noExtraTokens() {
  return strtok(nullptr, ",") == nullptr;
}

bool parseFloatToken(const char* token, float& value) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  char* end_ptr = nullptr;
  const double parsed = strtod(token, &end_ptr);
  if (!tokenFullyConsumed(token, end_ptr) || !isfinite(parsed)) {
    return false;
  }
  value = static_cast<float>(parsed);
  return true;
}

bool parseIntToken(const char* token, int& value) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  char* end_ptr = nullptr;
  const long parsed = strtol(token, &end_ptr, 10);
  if (!tokenFullyConsumed(token, end_ptr)) {
    return false;
  }
  value = static_cast<int>(parsed);
  return true;
}

bool parseSemicolonFloatTable(const char* token, float* values, size_t& count) {
  if (token == nullptr || values == nullptr) {
    return false;
  }

  count = 0;
  const char* cursor = token;
  while (*cursor != '\0') {
    while (isspace(static_cast<unsigned char>(*cursor))) {
      ++cursor;
    }
    if (*cursor == '\0') {
      break;
    }
    if (*cursor == ';') {
      return false;
    }

    char* end_ptr = nullptr;
    const double parsed = strtod(cursor, &end_ptr);
    if (end_ptr == cursor || !isfinite(parsed) || parsed <= 0.0 || count >= FSR_LOOKUP_TABLE_SIZE) {
      return false;
    }
    values[count++] = static_cast<float>(parsed);
    cursor = end_ptr;

    while (isspace(static_cast<unsigned char>(*cursor))) {
      ++cursor;
    }
    if (*cursor == ';') {
      ++cursor;
      continue;
    }
    if (*cursor != '\0') {
      return false;
    }
  }
  return count >= 2;
}

bool isIntegerToken(const char* token) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  const char* p = token;
  if (*p == '+' || *p == '-') {
    ++p;
  }
  if (*p == '\0') {
    return false;
  }
  while (*p != '\0') {
    if (!isdigit(static_cast<unsigned char>(*p))) {
      return false;
    }
    ++p;
  }
  return true;
}

void emitAck(Stream& response, int cmd_id, const char* command_name, const char* detail = nullptr) {
  response.print("ACK,");
  response.print(cmd_id);
  response.print(',');
  response.print(command_name);
  if (detail != nullptr && detail[0] != '\0') {
    response.print(',');
    response.print(detail);
  }
  response.println();
}

void emitNack(Stream& response, int cmd_id, const char* command_name, const char* reason, const char* detail = nullptr) {
  response.print("NACK,");
  response.print(cmd_id);
  response.print(',');
  response.print(command_name);
  response.print(',');
  response.print(reason);
  if (detail != nullptr && detail[0] != '\0') {
    response.print(',');
    response.print(detail);
  }
  response.println();
}

bool parseControlCommandTokens(CommandRequest& command, const char* mode_token) {
  // Legacy/control command payload: MODE,TARGET_FORCE_N,MOTOR_ENABLE
  // Examples:
  //   CMD,TRANSPARENCY,5.0,1
  //   CMD,42,SET_CONTROL,TRANSPARENCY,5.0,1
  char* target_token = strtok(nullptr, ",");
  char* enable_token = strtok(nullptr, ",");

  if (mode_token == nullptr || target_token == nullptr || enable_token == nullptr || !noExtraTokens()) {
    return false;
  }

  bool mode_ok = false;
  const ControlMode mode = parseControlMode(mode_token, mode_ok);
  if (!mode_ok) {
    return false;
  }

  float target_force_N = 0.0f;
  if (!parseFloatToken(target_token, target_force_N)) {
    return false;
  }

  bool bool_ok = false;
  const bool motor_enable = parseBoolToken(enable_token, bool_ok);
  if (!bool_ok) {
    return false;
  }

  command.mode = mode;
  command.target_force_N = target_force_N;
  command.motor_enable_request = motor_enable;
  command.valid = true;
  command.received_time_ms = millis();
  return true;
}

bool parseAssistanceDecisionModeText(const char* token, AssistanceDecisionMode& mode) {
  if (token == nullptr) {
    return false;
  }
  if (strcmp(token, "EMG_BASED") == 0 || strcmp(token, "EMG_STANCE") == 0 || strcmp(token, "0") == 0) {
    mode = AssistanceDecisionMode::EMG_BASED;
    return true;
  }
  if (strcmp(token, "IMU_BASED") == 0 || strcmp(token, "IMU_ANGLE") == 0 || strcmp(token, "1") == 0) {
    mode = AssistanceDecisionMode::IMU_BASED;
    return true;
  }
  return false;
}

bool fsrLookupConfigValid(const FsrLookupParameters& lookup) {
  if (lookup.table_count < 2 || lookup.table_count > FSR_LOOKUP_TABLE_SIZE ||
      lookup.fixed_resistor_ohm <= 0.0f || lookup.adc_max <= 0) {
    return false;
  }
  for (size_t i = 0; i < lookup.table_count; ++i) {
    if (!isfinite(lookup.force_table_kg[i]) || !isfinite(lookup.resistance_table_kohm[i]) ||
        lookup.force_table_kg[i] <= 0.0f || lookup.resistance_table_kohm[i] <= 0.0f) {
      return false;
    }
    for (size_t j = i + 1; j < lookup.table_count; ++j) {
      if (fabsf(lookup.resistance_table_kohm[i] - lookup.resistance_table_kohm[j]) < 1.0e-6f) {
        return false;
      }
    }
  }
  return true;
}


ParameterUpdateResult applyParameterUpdate(const char* key, const char* value_token, RuntimeParameters& parameters) {
  ParameterUpdateResult result;
  if (key == nullptr || value_token == nullptr) {
    return result;
  }

  if (strcmp(key, "stm32.tension_pi.kp_force") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.tension_pi.kp_force);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.ki_force") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.tension_pi.ki_force);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.kd_force") == 0) {
    result.known = true;
    float kd_force = parameters.tension_pi.kd_force;
    result.applied = parseFloatToken(value_token, kd_force) && kd_force >= 0.0f;
    if (result.applied) {
      parameters.tension_pi.kd_force = kd_force;
    }
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.assist_target_force_deadband_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_target_force_deadband_N);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.integral_limit_effort") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.tension_pi.integral_limit_effort);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.transparency_min_tension_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.transparency_min_tension_N);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.transparency_max_tension_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.transparency_max_tension_N);
    return result;
  }
  if (strcmp(key, "stm32.tension_pi.assist_target_tension_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_target_tension_N);
    return result;
  }
  if (strcmp(key, "stm32.assist_ramp.ramp_up_N_per_s") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_ramp.ramp_up_N_per_s);
    return result;
  }
  if (strcmp(key, "stm32.assist_ramp.ramp_down_N_per_s") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_ramp.ramp_down_N_per_s);
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.motor_pole_pairs") == 0) {
    result.known = true;
    result.applied = parseIntToken(value_token, parameters.motor_driver.motor_pole_pairs);
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.q_voltage_limit_V") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.motor_driver.q_voltage_limit_V);
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.supply_voltage_V") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.motor_driver.supply_voltage_V);
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.effort_deadband") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.motor_driver.effort_deadband);
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.direction_inverted") == 0) {
    result.known = true;
    bool ok = false;
    parameters.motor_driver.direction_inverted = parseBoolToken(value_token, ok);
    result.applied = ok;
    return result;
  }
  if (strcmp(key, "stm32.motor_driver.alignment_voltage_V") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.motor_driver.alignment_voltage_V);
    return result;
  }

  if (strcmp(key, "stm32.cable_force.scale_N_per_raw") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.cable_force_scale_N_per_raw);
    return result;
  }
  if (strcmp(key, "stm32.cable_force.offset_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.cable_force_offset_N);
    return result;
  }
  if (strcmp(key, "stm32.cable_force.slack_threshold_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.cable_slack_threshold_N);
    return result;
  }
  if (strcmp(key, "stm32.fsr.force_table_kg") == 0) {
    result.known = true;
    RuntimeParameters candidate = parameters;
    size_t count = 0;
    if (parseSemicolonFloatTable(value_token, candidate.fsr_lookup.force_table_kg, count)) {
      candidate.fsr_lookup.table_count = count;
      result.applied = fsrLookupConfigValid(candidate.fsr_lookup);
      if (result.applied) {
        parameters = candidate;
      }
    }
    return result;
  }
  if (strcmp(key, "stm32.fsr.resistance_table_kohm") == 0) {
    result.known = true;
    RuntimeParameters candidate = parameters;
    size_t count = 0;
    if (parseSemicolonFloatTable(value_token, candidate.fsr_lookup.resistance_table_kohm, count)) {
      candidate.fsr_lookup.table_count = count;
      result.applied = fsrLookupConfigValid(candidate.fsr_lookup);
      if (result.applied) {
        parameters = candidate;
      }
    }
    return result;
  }
  if (strcmp(key, "stm32.fsr.fixed_resistor_ohm") == 0) {
    result.known = true;
    RuntimeParameters candidate = parameters;
    if (parseFloatToken(value_token, candidate.fsr_lookup.fixed_resistor_ohm)) {
      result.applied = fsrLookupConfigValid(candidate.fsr_lookup);
      if (result.applied) {
        parameters = candidate;
      }
    }
    return result;
  }

  if (strcmp(key, "stm32.safety.cable_overtension_limit_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.cable_overtension_limit_N);
    return result;
  }
  if (strcmp(key, "stm32.safety.knee_extension_limit_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_extension_limit_deg);
    return result;
  }

  if (strcmp(key, "stm32.assist_decision.mode") == 0) {
    result.known = true;
    int mode_code = 0;
    bool mode_ok = false;
    result.applied = parseIntToken(value_token, mode_code);
    if (result.applied) {
      parameters.assist_decision_mode = parseAssistanceDecisionModeInt(mode_code, mode_ok);
      result.applied = mode_ok;
    }
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.transparency_force_N") == 0) {
    // Legacy key retained for compatibility. Use stm32.tension_pi.transparency_min_tension_N and
    // stm32.tension_pi.transparency_max_tension_N for the paper-style transparency band.
    result.known = true;
    float ignored = 0.0f;
    result.applied = parseFloatToken(value_token, ignored);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.assist_force_N") == 0 ||
      strcmp(key, "stm32.assist_decision.assist_target_tension_N") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_target_tension_N);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.emg_window_samples") == 0) {
    result.known = true;
    result.applied = parseIntToken(value_token, parameters.assist_emg_window_samples);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.emg_active_threshold_adc_rms") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_emg_active_threshold_adc_rms);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.heel_contact_threshold_adc") == 0 ||
      strcmp(key, "stm32.assist_decision.heel_contact_on_threshold_adc") == 0 ||
      strcmp(key, "stm32.assist_decision.heel_contact_off_threshold_adc") == 0) {
    result.known = true;
    result.applied = parseIntToken(value_token, parameters.assist_heel_contact_threshold_adc);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.heel_contact_threshold_N") == 0) {
    result.known = true;
    float threshold_N = parameters.assist_heel_contact_threshold_N;
    result.applied = parseFloatToken(value_token, threshold_N) && threshold_N >= 0.0f;
    if (result.applied) {
      parameters.assist_heel_contact_threshold_N = threshold_N;
    }
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.imu_min_assist_angle_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_imu_min_assist_angle_deg);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.imu_max_assist_angle_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_imu_max_assist_angle_deg);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.imu_thigh_offset_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_imu_thigh_offset_deg);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.imu_shank_offset_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_imu_shank_offset_deg);
    return result;
  }
  if (strcmp(key, "stm32.assist_decision.imu_relative_angle_sign") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.assist_imu_relative_angle_sign);
    return result;
  }

  if (strcmp(key, "stm32.knee_angle.rotation_axis") == 0) {
    result.known = true;
    result.applied = parseIntToken(value_token, parameters.knee_imu_rotation_axis);
    if (parameters.knee_imu_rotation_axis < 0) {
      parameters.knee_imu_rotation_axis = 0;
    }
    if (parameters.knee_imu_rotation_axis > 2) {
      parameters.knee_imu_rotation_axis = 2;
    }
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.gyro_rate_sign") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_gyro_rate_sign);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.acc_axis_1_sign") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_acc_axis_1_sign);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.acc_axis_2_sign") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_acc_axis_2_sign);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.straight_leg_offset_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_straight_leg_offset_deg);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.gyro_deadband_deg_s") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_gyro_deadband_deg_s);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.thigh_gyro_bias_deg_s") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_thigh_gyro_bias_deg_s);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.shank_gyro_bias_deg_s") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_shank_gyro_bias_deg_s);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.filter_alpha_stable") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_filter_alpha_stable);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.filter_alpha_dynamic") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_filter_alpha_dynamic);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.acc_full_trust_deviation_g") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_acc_full_trust_deviation_g);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.acc_no_trust_deviation_g") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_acc_no_trust_deviation_g);
    return result;
  }
  if (strcmp(key, "stm32.knee_angle.max_accel_correction_deg") == 0) {
    result.known = true;
    result.applied = parseFloatToken(value_token, parameters.knee_imu_max_accel_correction_deg);
    return result;
  }

  return result;
}

bool parseNewCmdLine(int cmd_id,
                     const char* command_name,
                     CommandRequest& command,
                     RuntimeParameters& parameters,
                     ProtocolCommandFlags& flags,
                     Stream& response) {
  if (command_name == nullptr || command_name[0] == '\0') {
    emitNack(response, cmd_id, "CMD", "missing_command");
    return false;
  }

  if (strcmp(command_name, "REQUEST_HELLO") == 0) {
    if (!noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    flags.request_hello = true;
    emitAck(response, cmd_id, command_name);
    return true;
  }

  if (strcmp(command_name, "REQUEST_STATE") == 0) {
    if (!noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    flags.request_state = true;
    emitAck(response, cmd_id, command_name);
    return true;
  }

  if (strcmp(command_name, "START_TELEM") == 0) {
    if (!noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    flags.start_telem = true;
    emitAck(response, cmd_id, command_name);
    return true;
  }

  if (strcmp(command_name, "STOP_TELEM") == 0) {
    if (!noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    flags.stop_telem = true;
    emitAck(response, cmd_id, command_name);
    return true;
  }

  if (strcmp(command_name, "SET_MOTOR_ENABLE") == 0) {
    char* enable_token = strtok(nullptr, ",");
    if (enable_token == nullptr || !noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    bool ok = false;
    const bool motor_enable = parseBoolToken(enable_token, ok);
    if (!ok) {
      emitNack(response, cmd_id, command_name, "bad_value");
      return false;
    }
    command.motor_enable_request = motor_enable;
    command.valid = true;
    command.received_time_ms = millis();
    obsNoteCommand("SET_MOTOR_ENABLE", motor_enable);
    emitAck(response, cmd_id, command_name, motor_enable ? "1" : "0");
    return true;
  }

  if (strcmp(command_name, "SET_CONTROL") == 0) {
    char* mode_token = strtok(nullptr, ",");
    if (!parseControlCommandTokens(command, mode_token)) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    obsNoteCommand("SET_CONTROL", command.motor_enable_request);
    emitAck(response, cmd_id, command_name, controlModeToString(command.mode));
    return true;
  }

  if (strcmp(command_name, "SET_ASSISTANCE_STRATEGY") == 0) {
    char* strategy_token = strtok(nullptr, ",");
    if (strategy_token == nullptr || !noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    AssistanceDecisionMode mode = parameters.assist_decision_mode;
    if (!parseAssistanceDecisionModeText(strategy_token, mode)) {
      emitNack(response, cmd_id, command_name, "bad_value", strategy_token);
      return false;
    }
    parameters.assist_decision_mode = mode;
    emitAck(response, cmd_id, command_name, assistanceDecisionModeToString(mode));
    return true;
  }

  if (strcmp(command_name, "SET_PARAM") == 0) {
    const char* key = strtok(nullptr, ",");
    const char* value = strtok(nullptr, ",");
    if (key == nullptr || value == nullptr || !noExtraTokens()) {
      emitNack(response, cmd_id, command_name, "bad_format");
      return false;
    }
    const ParameterUpdateResult update = applyParameterUpdate(key, value, parameters);
    if (!update.known) {
      emitNack(response, cmd_id, command_name, "unknown_key", key);
      return false;
    }
    if (!update.applied) {
      emitNack(response, cmd_id, command_name, "bad_value", key);
      return false;
    }
    emitAck(response, cmd_id, command_name, key);
    return true;
  }

  emitNack(response, cmd_id, command_name, "unknown_command");
  return false;
}

bool parseLine(char* line,
               CommandRequest& command,
               RuntimeParameters& parameters,
               ProtocolCommandFlags& flags,
               Stream& response) {
  char* token = strtok(line, ",");
  if (token == nullptr) {
    return false;
  }

  if (strcmp(token, "CMD") == 0) {
    char* second_token = strtok(nullptr, ",");
    if (second_token == nullptr) {
      emitNack(response, 0, "CMD", "bad_format");
      return false;
    }

    if (isIntegerToken(second_token)) {
      int cmd_id = 0;
      if (!parseIntToken(second_token, cmd_id)) {
        emitNack(response, 0, "CMD", "bad_cmd_id");
        return false;
      }
      char* command_name = strtok(nullptr, ",");
      return parseNewCmdLine(cmd_id, command_name, command, parameters, flags, response);
    }

    // Backward-compatible legacy control command: CMD,MODE,TARGET_FORCE_N,MOTOR_ENABLE
    if (!parseControlCommandTokens(command, second_token)) {
      emitNack(response, 0, "CMD", "bad_format");
      return false;
    }
    obsNoteCommand("LEGACY_CONTROL", command.motor_enable_request);
    emitAck(response, 0, "CMD", controlModeToString(command.mode));
    return true;
  }

  if (strcmp(token, "PARAM") == 0) {
    const char* key = strtok(nullptr, ",");
    const char* value = strtok(nullptr, ",");
    if (key == nullptr || value == nullptr || !noExtraTokens()) {
      emitNack(response, 0, "PARAM", "bad_format");
      return false;
    }

    const ParameterUpdateResult update = applyParameterUpdate(key, value, parameters);
    if (!update.known) {
      emitNack(response, 0, "PARAM", "unknown_key", key);
      return false;
    }
    if (!update.applied) {
      emitNack(response, 0, "PARAM", "bad_value", key);
      return false;
    }

    emitAck(response, 0, "PARAM", key);
    return true;
  }

  emitNack(response, 0, "LINE", "unknown_prefix", token);
  return false;
}


}  // namespace

void initializeCommandParser() {
  command_index = 0;
  command_buffer[0] = '\0';
}

bool readCommandFromStream(Stream& input, CommandRequest& command, RuntimeParameters& parameters) {
  ProtocolCommandFlags ignored_flags;
  return readCommandFromStream(input, command, parameters, ignored_flags);
}

bool readCommandFromStream(Stream& input,
                           CommandRequest& command,
                           RuntimeParameters& parameters,
                           ProtocolCommandFlags& protocol_flags) {
  bool parsed_any_line = false;

  while (input.available() > 0) {
    const char c = static_cast<char>(input.read());

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      command_buffer[command_index] = '\0';
      if (command_index > 0) {
        if (parseLine(command_buffer, command, parameters, protocol_flags, input)) {
          parsed_any_line = true;
        }
      }
      command_index = 0;
      command_buffer[0] = '\0';
      continue;
    }

    if (command_index < COMMAND_BUFFER_SIZE - 1) {
      command_buffer[command_index++] = c;
    } else {
      emitNack(input, 0, "LINE", "too_long");
      command_index = 0;
      command_buffer[0] = '\0';
    }
  }

  return parsed_any_line;
}

}  // namespace exo
