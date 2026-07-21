#pragma once

#include <Arduino.h>
#include <Preferences.h>

struct NodeCalibration {
  bool valid = false;
  uint32_t schema = 1;
  float zero_electric_angle = 0.0f;
  int sensor_direction = 1;
  int current_pin_a = 39;
  int current_pin_b = 36;
  int current_pin_c = -12345;
  float current_gain_a = 2.0f;
  float current_gain_b = 2.0f;
  float current_gain_c = 2.0f;

  float supply_voltage_v = 12.0f;
  float driver_voltage_limit_v = 3.0f;
  float alignment_voltage_v = 1.5f;
  float max_current_a = 0.50f;
  float max_velocity_rad_s = 12.0f;
  float min_position_rad = -3.14159f;
  float max_position_rad = 3.14159f;
  float current_slew_a_s = 2.0f;
  float current_p = 2.0f;
  float current_i = 200.0f;
  float torque_constant_nm_a = 0.0f;
  int user_direction_sign = 1;
};

class CalibrationStore {
 public:
  bool load(NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", true)) return false;
    const bool valid = prefs.getBool("valid", false);
    const uint32_t schema = prefs.getUInt("schema", 0);
    if (!valid || schema != 1U) {
      prefs.end();
      return false;
    }

    cal.valid = true;
    cal.schema = schema;
    cal.zero_electric_angle = prefs.getFloat("zero_e", 0.0f);
    cal.sensor_direction = prefs.getInt("sdir", 1);
    cal.current_pin_a = prefs.getInt("pin_a", 39);
    cal.current_pin_b = prefs.getInt("pin_b", 36);
    cal.current_pin_c = prefs.getInt("pin_c", -12345);
    cal.current_gain_a = prefs.getFloat("gain_a", 2.0f);
    cal.current_gain_b = prefs.getFloat("gain_b", 2.0f);
    cal.current_gain_c = prefs.getFloat("gain_c", 2.0f);
    cal.supply_voltage_v = prefs.getFloat("supply", 12.0f);
    cal.driver_voltage_limit_v = prefs.getFloat("vlimit", 3.0f);
    cal.alignment_voltage_v = prefs.getFloat("valign", 1.5f);
    cal.max_current_a = prefs.getFloat("imax", 0.50f);
    cal.max_velocity_rad_s = prefs.getFloat("vmax", 12.0f);
    cal.min_position_rad = prefs.getFloat("amin", -3.14159f);
    cal.max_position_rad = prefs.getFloat("amax", 3.14159f);
    cal.current_slew_a_s = prefs.getFloat("slew", 2.0f);
    cal.current_p = prefs.getFloat("cur_p", 2.0f);
    cal.current_i = prefs.getFloat("cur_i", 200.0f);
    cal.torque_constant_nm_a = prefs.getFloat("kt", 0.0f);
    cal.user_direction_sign = prefs.getInt("udir", 1);
    prefs.end();
    return true;
  }

  bool save(const NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    prefs.putBool("valid", false);
    prefs.putUInt("schema", 1U);
    prefs.putFloat("zero_e", cal.zero_electric_angle);
    prefs.putInt("sdir", cal.sensor_direction);
    prefs.putInt("pin_a", cal.current_pin_a);
    prefs.putInt("pin_b", cal.current_pin_b);
    prefs.putInt("pin_c", cal.current_pin_c);
    prefs.putFloat("gain_a", cal.current_gain_a);
    prefs.putFloat("gain_b", cal.current_gain_b);
    prefs.putFloat("gain_c", cal.current_gain_c);
    prefs.putFloat("supply", cal.supply_voltage_v);
    prefs.putFloat("vlimit", cal.driver_voltage_limit_v);
    prefs.putFloat("valign", cal.alignment_voltage_v);
    prefs.putFloat("imax", cal.max_current_a);
    prefs.putFloat("vmax", cal.max_velocity_rad_s);
    prefs.putFloat("amin", cal.min_position_rad);
    prefs.putFloat("amax", cal.max_position_rad);
    prefs.putFloat("slew", cal.current_slew_a_s);
    prefs.putFloat("cur_p", cal.current_p);
    prefs.putFloat("cur_i", cal.current_i);
    prefs.putFloat("kt", cal.torque_constant_nm_a);
    prefs.putInt("udir", cal.user_direction_sign);
    prefs.putBool("valid", true);
    prefs.end();
    return true;
  }

  bool erase() {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    const bool ok = prefs.clear();
    prefs.end();
    return ok;
  }
};
