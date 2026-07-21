from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MKS = (ROOT / "firmware/MKS_Slave_Node/MKS_Slave_Node.ino").read_text(encoding="utf-8")
UNO = (ROOT / "firmware/UNO_Q_Master_Bench/UNO_Q_Master_Bench.ino").read_text(encoding="utf-8")
CAL = (ROOT / "firmware/MKS_Slave_Node/CalibrationStore.h").read_text(encoding="utf-8")


def test_mks_is_safe_slave_node() -> None:
    assert "digitalWrite(M0_ENABLE, LOW)" in MKS
    assert "NODE_WATCHDOG_MS" in MKS
    assert '"MASTER_TIMEOUT"' in MKS
    assert '"SET_IQ"' in MKS
    assert "motor.torque_controller = TorqueControlType::foc_current" in MKS


def test_calibration_is_persistent() -> None:
    assert "Preferences" in CAL
    assert 'prefs.putFloat("zero_e"' in CAL
    assert 'prefs.putBool("valid", true)' in CAL
    assert "current_sense.skip_align = true" in MKS
    assert "motor.zero_electric_angle = config.zero_electric_angle" in MKS


def test_unoq_owns_final_like_outer_control() -> None:
    assert "CONTROL_PERIOD_US = 10000" in UNO
    assert "position_pid.update" in UNO
    assert "velocity_pid.update" in UNO
    assert 'Serial1.print("MKS_CMD,0,SET_IQ,"' in UNO
    assert '"NODE_LINK_TIMEOUT"' in UNO
    assert '"HOST_TIMEOUT"' in UNO
