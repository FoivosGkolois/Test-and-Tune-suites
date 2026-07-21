from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MKS_PATH = ROOT / "firmware/MKS_Slave_Node/MKS_Slave_Node.ino"
MASTER_FILES = list((ROOT / "firmware").glob("*_Master_Bench/*.ino"))
assert len(MASTER_FILES) == 1, f"Expected one Arduino master .ino, found {MASTER_FILES}"
MKS = MKS_PATH.read_text(encoding="utf-8")
MASTER = MASTER_FILES[0].read_text(encoding="utf-8")
CAL = (ROOT / "firmware/MKS_Slave_Node/CalibrationStore.h").read_text(encoding="utf-8")


def test_exactly_two_permanent_sketches() -> None:
    sketches = list((ROOT / "firmware").rglob("*.ino"))
    assert len(sketches) == 2, sketches


def test_mks_is_safe_slave_node() -> None:
    assert "digitalWrite(M0_ENABLE, LOW)" in MKS
    assert "OWNER_WATCHDOG_MS" in MKS
    assert '"COMMAND_TIMEOUT"' in MKS
    assert '"SET_IQ"' in MKS
    assert '"SET_VOLTAGE"' in MKS
    assert '"CLAIM"' in MKS
    assert "USB_DIRECT" in MKS and "UART_MASTER" in MKS
    assert "motor.torque_controller = TorqueControlType::foc_current" in MKS


def test_calibration_is_persistent() -> None:
    assert "Preferences" in CAL
    assert 'prefs.putFloat("zero_e"' in CAL
    assert 'prefs.putBool("valid", true)' in CAL
    assert "current_sense.skip_align = true" in MKS
    assert "motor.zero_electric_angle = config.zero_electric_angle" in MKS


def test_master_owns_final_like_outer_control() -> None:
    assert "CONTROL_PERIOD_US = 10000" in MASTER
    assert "position_pid.update" in MASTER
    assert "velocity_pid.update" in MASTER
    assert 'Serial1.print("MKS_CMD,0,SET_IQ,"' in MASTER
    assert '"NODE_LINK_TIMEOUT"' in MASTER
    assert '"HOST_TIMEOUT"' in MASTER


def test_24v_configurable_and_board_ceiling() -> None:
    assert "supply_voltage_v = 24.0f" in CAL
    assert "12.0f, 24.0f" in MKS
    assert "board_current_ceiling_a = 6.0f" in MKS
    assert "motor_current_rating_a" in MKS


def test_encoder_check_is_i2c_only() -> None:
    combined = MKS + MASTER + CAL
    assert "AS5600_STATUS_REGISTER" not in combined
    assert "0x0B" not in MKS
    assert "ENCODER_I2C" in MKS


def test_uart_pins_are_mks_configurable() -> None:
    assert '"SET_UART_PINS"' in MKS
    assert '"SET_UART_PINS"' in MASTER
    assert "config.uart_rx_pin" in MKS
    assert "config.uart_tx_pin" in MKS
    assert "Serial1.begin(NODE_BAUD)" in MASTER
