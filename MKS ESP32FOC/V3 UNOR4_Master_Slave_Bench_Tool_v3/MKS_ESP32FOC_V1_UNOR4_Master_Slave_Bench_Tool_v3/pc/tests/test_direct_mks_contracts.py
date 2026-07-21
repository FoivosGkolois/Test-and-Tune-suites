from pathlib import Path
import importlib.util

ROOT = Path(__file__).resolve().parents[2]
MKS = (ROOT / "firmware/MKS_Slave_Node/MKS_Slave_Node.ino").read_text(encoding="utf-8")
DIRECT = (ROOT / "pc/direct_mks_gui.py").read_text(encoding="utf-8")


def test_one_mks_firmware_supports_all_direct_stages():
    for token in ["CURRENT_ZERO", "INIT_VOLTAGE_FOC", "CALIBRATE", "INIT_SAVED", "SET_IQ", "SET_VOLTAGE"]:
        assert f'"{token}"' in MKS


def test_no_magnet_strength_checks_anywhere():
    combined = "\n".join(p.read_text(encoding="utf-8", errors="ignore") for p in [ROOT / "firmware/MKS_Slave_Node/MKS_Slave_Node.ino", ROOT / "firmware/MKS_Slave_Node/node_common.h", ROOT / "pc/direct_mks_gui.py"])
    for forbidden in ["TOO_WEAK", "TOO_STRONG", "MAGNET_RANGE", "MAGNET_WARNING", "AS5600_STATUS_REGISTER"]:
        assert forbidden not in combined


def test_direct_gui_has_progressive_views_and_configurable_uart():
    for view in ["encoder", "current_zero", "voltage_foc", "current_foc", "basic", "pid", "profiles", "full"]:
        assert f'"{view}"' in DIRECT
    assert "SET_UART_PINS" in DIRECT
    assert "Supply voltage [12–24 V]" in DIRECT


def test_direct_launchers_exist():
    launchers = list(ROOT.glob("DIRECT_*.bat"))
    assert len(launchers) == 8, launchers


def test_mks_telemetry_keeps_master_prefix_and_adds_direct_fields():
    assert 'out.print("MKS_TEL,")' in MKS
    assert "runtimeModeName()" in MKS
    assert "raw_angle" in MKS
