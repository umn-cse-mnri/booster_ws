import importlib.util
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/policy_rollout_gate.py"
spec = importlib.util.spec_from_file_location("policy_rollout_gate", SCRIPT)
assert spec is not None and spec.loader is not None
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


def config():
    return module.RolloutGateConfig(
        action_scale=1.0,
        action_clip=1.0,
        max_joint_velocity_rad_s=1.0,
        control_dt_s=0.02,
    )


def test_rollout_gate_accepts_standing_zero_actions():
    ok, errors = module.evaluate_rollout_actions([[0.0] * 12] * 10, config())

    assert ok, errors


def test_rollout_gate_rejects_nan_action():
    actions = [0.0] * 12
    actions[0] = float("nan")

    ok, errors = module.evaluate_rollout_actions([actions], config())

    assert not ok
    assert any("not finite" in error for error in errors)


def test_rollout_gate_rejects_clip_violation():
    actions = [0.0] * 12
    actions[4] = 1.25

    ok, errors = module.evaluate_rollout_actions([actions], config())

    assert not ok
    assert any("action" in error and "exceeds" in error for error in errors)


def test_rollout_gate_rejects_joint_limit_violation():
    actions = [0.0] * 12
    actions[5] = 1.0  # left ankle roll: authority would exceed +/-0.349 rad

    ok, errors = module.evaluate_rollout_actions([actions], config())

    assert not ok
    assert any("outside" in error for error in errors)


def test_rollout_gate_rejects_target_rate_violation():
    first = [0.0] * 12
    second = [0.0] * 12
    second[0] = 1.0

    ok, errors = module.evaluate_rollout_actions([first, second], config())

    assert not ok
    assert any("target rate" in error for error in errors)


def test_mujoco_policy_constants_use_manifest_authority():
    source = (
        ROOT / "src/k1_sim_gazebo/scripts/mujoco_fleet_policy.py"
    ).read_text()

    assert "ACTION_SCALE = 1.0" in source
    assert "missing deployment manifest" in source
    assert "ACTION_SCALE mismatch" in source
