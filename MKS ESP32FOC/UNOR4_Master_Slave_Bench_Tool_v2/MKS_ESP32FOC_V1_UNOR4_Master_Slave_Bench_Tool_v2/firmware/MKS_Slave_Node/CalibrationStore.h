#pragma once

#include <Arduino.h>
#include <Preferences.h>

struct NodeCalibration {
  bool valid = false;
  uint32_t schema = 2;
  float zero_electric_angle = 0.0f;
  int sensor_direction = 1;
  int current_pin_a = 39;
  int current_pin_b = 36;
  int current_pin_c = -12345;
  float current_gain_a = 2.0f;
  float current_gain_b = 2.0f;
  float current_gain_c = 2.0f;

  // Runtime settings. These are configurable from the PC GUI through the Arduino master.
  float supply_voltage_v = 24.0f;
  float driver_voltage_limit_v = 3.0f;
  float alignment_voltage_v = 1.5f;
  float board_current_ceiling_a = 6.0f;  // V1 manual single-channel peak ceiling; not a continuous recommendation.
  float motor_current_rating_a = 4.0f;
  float max_current_a = 0.50f;
  float max_velocity_rad_s = 12.0f;
  float min_position_rad = -3.14159f;
  float max_position_rad = 3.14159f;
  float current_slew_a_s = 2.0f;
  float current_p = 2.0f;
  float current_i = 200.0f;
  float torque_constant_nm_a = 0.0f;
  int user_direction_sign = 1;

  // MKS-side UART pins. Arduino hardware Serial1 remains fixed on D0/D1.
  int uart_rx_pin = 23;
  int uart_tx_pin = 5;
  int hardware_enable_pin = -1;  // optional; -1 disables the extra wire
  int hardware_enable_active_level = 1;
};

class CalibrationStore {
 public:
  // Settings are loaded even when the FOC calibration is not valid yet.
  // The return value reports only whether a reusable FOC calibration exists.
  bool load(NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", true)) return false;

    cal.schema = prefs.getUInt("schema", 2U);
    cal.zero_electric_angle = prefs.getFloat("zero_e", 0.0f);
    cal.sensor_direction = prefs.getInt("sdir", 1);
    cal.current_pin_a = prefs.getInt("pin_a", 39);
    cal.current_pin_b = prefs.getInt("pin_b", 36);
    cal.current_pin_c = prefs.getInt("pin_c", -12345);
    cal.current_gain_a = prefs.getFloat("gain_a", 2.0f);
    cal.current_gain_b = prefs.getFloat("gain_b", 2.0f);
    cal.current_gain_c = prefs.getFloat("gain_c", 2.0f);

    cal.supply_voltage_v = prefs.getFloat("supply", 24.0f);
    cal.driver_voltage_limit_v = prefs.getFloat("vlimit", 3.0f);
    cal.alignment_voltage_v = prefs.getFloat("valign", 1.5f);
    cal.board_current_ceiling_a = 6.0f;
    cal.motor_current_rating_a = prefs.getFloat("motor_imax", 4.0f);
    cal.max_current_a = prefs.getFloat("imax", 0.50f);
    cal.max_velocity_rad_s = prefs.getFloat("vmax", 12.0f);
    cal.min_position_rad = prefs.getFloat("amin", -3.14159f);
    cal.max_position_rad = prefs.getFloat("amax", 3.14159f);
    cal.current_slew_a_s = prefs.getFloat("slew", 2.0f);
    cal.current_p = prefs.getFloat("cur_p", 2.0f);
    cal.current_i = prefs.getFloat("cur_i", 200.0f);
    cal.torque_constant_nm_a = prefs.getFloat("kt", 0.0f);
    cal.user_direction_sign = prefs.getInt("udir", 1);
    cal.uart_rx_pin = prefs.getInt("uart_rx", 23);
    cal.uart_tx_pin = prefs.getInt("uart_tx", 5);
    cal.hardware_enable_pin = prefs.getInt("hw_en_pin", -1);
    cal.hardware_enable_active_level = prefs.getInt("hw_en_lvl", 1) ? 1 : 0;

    const bool valid = prefs.getBool("valid", false);
    prefs.end();
    cal.valid = valid;
    return valid;
  }

  bool save(const NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    prefs.putBool("valid", false);
    saveCommon(prefs, cal);
    prefs.putFloat("zero_e", cal.zero_electric_angle);
    prefs.putInt("sdir", cal.sensor_direction);
    prefs.putInt("pin_a", cal.current_pin_a);
    prefs.putInt("pin_b", cal.current_pin_b);
    prefs.putInt("pin_c", cal.current_pin_c);
    prefs.putFloat("gain_a", cal.current_gain_a);
    prefs.putFloat("gain_b", cal.current_gain_b);
    prefs.putFloat("gain_c", cal.current_gain_c);
    prefs.putBool("valid", true);
    prefs.end();
    return true;
  }

  // Saves configurable settings without declaring a FOC calibration valid.
  bool saveSettings(const NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    const bool existing_valid = prefs.getBool("valid", false);
    saveCommon(prefs, cal);
    prefs.putBool("valid", existing_valid);
    prefs.end();
    return true;
  }

  bool eraseCalibrationKeepSettings(const NodeCalibration& cal) {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    saveCommon(prefs, cal);
    prefs.remove("zero_e");
    prefs.remove("sdir");
    prefs.remove("pin_a");
    prefs.remove("pin_b");
    prefs.remove("pin_c");
    prefs.remove("gain_a");
    prefs.remove("gain_b");
    prefs.remove("gain_c");
    prefs.putBool("valid", false);
    prefs.end();
    return true;
  }

  bool eraseAll() {
    Preferences prefs;
    if (!prefs.begin("mks_node", false)) return false;
    const bool ok = prefs.clear();
    prefs.end();
    return ok;
  }

 private:
  static void saveCommon(Preferences& prefs, const NodeCalibration& cal) {
    prefs.putUInt("schema", 2U);
    prefs.putFloat("supply", cal.supply_voltage_v);
    prefs.putFloat("vlimit", cal.driver_voltage_limit_v);
    prefs.putFloat("valign", cal.alignment_voltage_v);
    prefs.putFloat("motor_imax", cal.motor_current_rating_a);
    prefs.putFloat("imax", cal.max_current_a);
    prefs.putFloat("vmax", cal.max_velocity_rad_s);
    prefs.putFloat("amin", cal.min_position_rad);
    prefs.putFloat("amax", cal.max_position_rad);
    prefs.putFloat("slew", cal.current_slew_a_s);
    prefs.putFloat("cur_p", cal.current_p);
    prefs.putFloat("cur_i", cal.current_i);
    prefs.putFloat("kt", cal.torque_constant_nm_a);
    prefs.putInt("udir", cal.user_direction_sign);
    prefs.putInt("uart_rx", cal.uart_rx_pin);
    prefs.putInt("uart_tx", cal.uart_tx_pin);
    prefs.putInt("hw_en_pin", cal.hardware_enable_pin);
    prefs.putInt("hw_en_lvl", cal.hardware_enable_active_level ? 1 : 0);
  }
};
