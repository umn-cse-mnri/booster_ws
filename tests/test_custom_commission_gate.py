import importlib.util
import math
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/custom_commission_gate.py"
spec = importlib.util.spec_from_file_location("custom_commission_gate", SCRIPT)
assert spec is not None and spec.loader is not None
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


def test_initial_custom_profile_accepts_only_zero_velocity():
    limits = module.CommissionLimits()

    ok, errors = module.evaluate_commission_command(0.0, 0.0, 0.0, limits)

    assert ok, errors


def test_initial_custom_profile_blocks_nonzero_forward_velocity():
    ok, errors = module.evaluate_commission_command(0.05, 0.0, 0.0, module.CommissionLimits())

    assert not ok
    assert any("vx" in error for error in errors)


def test_ramped_profile_enforces_independent_axis_limits():
    limits = module.CommissionLimits(forward_m_s=0.10, lateral_m_s=0.03, yaw_rad_s=0.05)

    ok, errors = module.evaluate_commission_command(0.08, 0.02, 0.04, limits)

    assert ok, errors


def test_ramped_profile_rejects_an_exceeded_axis():
    limits = module.CommissionLimits(forward_m_s=0.10, lateral_m_s=0.03, yaw_rad_s=0.05)

    ok, errors = module.evaluate_commission_command(0.11, 0.02, 0.04, limits)

    assert not ok
    assert any("vx" in error for error in errors)


def test_nan_velocity_is_rejected():
    ok, errors = module.evaluate_commission_command(float("nan"), 0.0, 0.0, module.CommissionLimits())

    assert not ok
    assert any("finite" in error for error in errors)


def test_real_launch_custom_profile_arguments_are_static():
    source = (ROOT / "src/k1_bringup/launch/real.launch.py").read_text()

    assert "enable_custom" in source
    assert "enable_prepare" in source
    assert "enable_motion" in source
    assert "monitor_policy" in source
