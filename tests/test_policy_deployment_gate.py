import importlib.util
import sys
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/validate_policy_deployment.py"
spec = importlib.util.spec_from_file_location("validate_policy_deployment", SCRIPT)
assert spec is not None and spec.loader is not None
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


def test_velocity_manifest_blocks_placeholder_export():
    ok, errors = module.validate(ROOT / "models/k1_velocity_policy.yaml")

    assert not ok
    assert any("Git LFS pointer" in error for error in errors)
    assert any("artifact_status" in error for error in errors)


def test_velocity_manifest_joint_order_matches_deployment():
    ok, errors = module.validate(ROOT / "models/k1_velocity_policy.yaml")

    assert not ok
    assert "joint_order does not match the K1 12-leg deployment order" not in errors


def test_placeholder_is_not_a_loadable_torchscript_file():
    policy = ROOT / "models/k1_velocity_policy.pt"

    assert module.is_git_lfs_pointer(policy)


def test_ready_manifest_passes_for_synthetic_torchscript(tmp_path):
    torch = pytest.importorskip("torch")

    class SimplePolicy(torch.nn.Module):
        def forward(self, obs):
            return torch.zeros((obs.shape[0], 12))

    policy_path = tmp_path / "policy.pt"
    torch.jit.trace(SimplePolicy(), torch.zeros(1, 50)).save(str(policy_path))

    manifest_path = tmp_path / "policy.yaml"
    text = """artifact_status: ready
policy: policy.pt
format: torchscript
source: test
input_mode: latest
observation_dim: 50
history_length: 1
action_dim: 12
control_frequency_hz: 50.0
action_scale: 1.0
action_clip: 1.0
default_joint_positions:
"""
    text += "".join(f"  {name}: 0.0\n" for name in module.LEG_JOINTS)
    text += "joint_order:\n"
    text += "".join(f"  - {name}\n" for name in module.LEG_JOINTS)
    text += "base_linear_velocity: removed\n"
    text += "gains: {}\n"
    text += f"sha256: {module.sha256(policy_path)}\n"
    manifest_path.write_text(text)

    ok, errors = module.validate(manifest_path)

    assert ok, errors
