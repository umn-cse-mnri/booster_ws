import importlib.util
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/real_launch_preflight.py"
spec = importlib.util.spec_from_file_location("real_launch_preflight", SCRIPT)
assert spec is not None and spec.loader is not None
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


def profile(name, *, hardware=False, motion=False, prepare=False,
            policy=False, monitor=False, custom=False):
    return module.LaunchProfile(name, hardware, motion, prepare, policy, monitor, custom)


def test_default_profile_passes():
    ok, errors = module.evaluate(profile("default"))
    assert ok, errors


def test_state_only_profile_passes():
    ok, errors = module.evaluate(profile("state-only", hardware=True))
    assert ok, errors


def test_prepared_hold_profile_passes():
    ok, errors = module.evaluate(profile("prepared-hold", hardware=True, motion=True, prepare=True))
    assert ok, errors


def test_policy_monitor_profile_passes():
    ok, errors = module.evaluate(profile("policy-monitor", hardware=True, policy=True, monitor=True))
    assert ok, errors


def test_suspended_policy_profile_passes():
    ok, errors = module.evaluate(profile("suspended-policy", hardware=True, motion=True,
                                        prepare=True, policy=True))
    assert ok, errors


def test_custom_policy_profile_passes():
    ok, errors = module.evaluate(profile("custom-policy", hardware=True, motion=True,
                                         prepare=True, policy=True, custom=True))
    assert ok, errors


def test_motion_requires_hardware():
    ok, errors = module.evaluate(profile("prepared-hold", motion=True, prepare=True))
    assert not ok
    assert any("motion requires hardware" in error for error in errors)


def test_custom_and_monitor_cannot_be_combined():
    ok, errors = module.evaluate(profile("custom-policy", hardware=True, motion=True,
                                         prepare=True, policy=True, monitor=True, custom=True))
    assert not ok
    assert any("cannot be enabled together" in error for error in errors)


def test_real_launch_exposes_preflight_profile_argument():
    source = (ROOT / "src/k1_bringup/launch/real.launch.py").read_text()

    assert "DeclareLaunchArgument('profile'" in source
    assert "launch_preflight" in source
