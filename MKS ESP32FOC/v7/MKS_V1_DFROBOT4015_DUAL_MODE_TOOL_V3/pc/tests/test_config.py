import pytest
from pc.config_model import ToolConfig

def test_defaults_are_valid():
    cfg = ToolConfig()
    cfg.validate()
    assert cfg.p_q == 10.0
    assert cfg.voltage_bench_uq_v == 0.5
    assert cfg.current_bench_a == 0.2

def test_linked_dq():
    cfg = ToolConfig(link_dq=True, p_q=4.0, i_q=7.0, tf_q_s=0.003, p_d=99.0)
    cfg.validate()
    assert cfg.p_d == 4.0
    assert cfg.i_d == 7.0
    assert cfg.tf_d_s == 0.003

def test_voltage_range():
    with pytest.raises(ValueError):
        ToolConfig(voltage_bench_uq_v=23.0).validate()

def test_current_range():
    with pytest.raises(ValueError):
        ToolConfig(current_bench_a=4.01).validate()
