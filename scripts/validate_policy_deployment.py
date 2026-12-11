#!/usr/bin/env python3
"""Offline Stage-0 gate for a K1 locomotion policy deployment manifest."""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

import yaml

LEG_JOINTS = (
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw",
    "Left_Knee_Pitch", "Left_Ankle_Pitch", "Left_Ankle_Roll",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw",
    "Right_Knee_Pitch", "Right_Ankle_Pitch", "Right_Ankle_Roll",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def is_git_lfs_pointer(path: Path) -> bool:
    try:
        text = path.read_text(errors="replace")
    except OSError:
        return False
    return text.startswith("version https://git-lfs.github.com/spec/v1")


def validate(manifest_path: Path) -> tuple[bool, list[str]]:
    errors: list[str] = []
    try:
        manifest = yaml.safe_load(manifest_path.read_text())
    except Exception as exc:
        return False, [f"cannot read manifest: {exc}"]

    required = (
        "artifact_status", "policy", "format", "input_mode", "observation_dim",
        "action_dim", "control_frequency_hz", "action_scale", "action_clip",
        "default_joint_positions", "joint_order", "base_linear_velocity", "gains",
    )
    missing = [name for name in required if name not in manifest]
    if missing:
        errors.append("missing manifest fields: " + ", ".join(missing))

    if tuple(manifest.get("joint_order", ()) ) != LEG_JOINTS:
        errors.append("joint_order does not match the K1 12-leg deployment order")

    defaults = manifest.get("default_joint_positions")
    if not isinstance(defaults, dict):
        errors.append("default_joint_positions must be a joint-name mapping")
    elif tuple(defaults) != LEG_JOINTS:
        errors.append("default_joint_positions keys must match the 12-leg joint order")
    elif any(value != 0.0 for value in defaults.values()):
        errors.append("default_joint_positions must describe the current zero-leg baseline")

    if manifest.get("action_dim") != 12:
        errors.append("action_dim must be 12")
    if manifest.get("observation_dim") not in (50,):
        errors.append("observation_dim must be 50 for the current P2 export")
    if manifest.get("input_mode") not in ("latest", "stacked"):
        errors.append("input_mode must be latest or stacked")
    if manifest.get("input_mode") == "latest" and manifest.get("history_length") != 1:
        errors.append("latest input mode requires history_length=1")
    if manifest.get("control_frequency_hz") != 50.0:
        errors.append("control_frequency_hz must be 50.0")
    action_scale = manifest.get("action_scale")
    action_clip = manifest.get("action_clip")
    if not isinstance(action_scale, (int, float)):
        errors.append("action_scale must be numeric")
    if not isinstance(action_clip, (int, float)):
        errors.append("action_clip must be numeric")
    if manifest.get("format") != "torchscript":
        errors.append("format must be torchscript")

    base_linear_velocity = manifest.get("base_linear_velocity")
    if base_linear_velocity not in ("blocked_unmeasured", "removed", "estimated"):
        errors.append("base_linear_velocity must be removed, estimated, or explicitly blocked")
    if manifest.get("artifact_status") == "ready" and base_linear_velocity == "blocked_unmeasured":
        errors.append("ready artifact cannot leave base_linear_velocity blocked_unmeasured")

    policy_path = manifest_path.parent / str(manifest.get("policy", ""))
    if not policy_path.is_file():
        errors.append(f"policy file missing: {policy_path}")
    elif is_git_lfs_pointer(policy_path):
        errors.append(f"policy is a Git LFS pointer, not a loadable export: {policy_path}")

    if manifest.get("artifact_status") != "ready":
        errors.append("artifact_status must be ready after export and policy probe validation")

    expected_sha = manifest.get("sha256")
    if policy_path.is_file() and not is_git_lfs_pointer(policy_path):
        if not isinstance(expected_sha, str) or len(expected_sha) != 64:
            errors.append("manifest sha256 must be the 64-character SHA-256 of the export")
        else:
            actual_sha = sha256(policy_path)
            if expected_sha.lower() != actual_sha:
                errors.append("policy SHA-256 does not match manifest")

    if errors:
        return False, errors

    try:
        import torch
        policy = torch.jit.load(str(policy_path), map_location="cpu")
        policy.eval()
        input_dim = int(manifest["observation_dim"])
        if manifest["input_mode"] == "stacked":
            input_dim *= int(manifest["history_length"])
        with torch.no_grad():
            output = policy(torch.zeros(1, input_dim))
        if output.numel() != manifest["action_dim"]:
            errors.append(f"policy output dim {output.numel()} != {manifest['action_dim']}")
    except Exception as exc:
        errors.append(f"TorchScript load/probe failed: {exc}")

    return not errors, errors


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", nargs="?", default="models/k1_velocity_policy.yaml")
    args = parser.parse_args()

    ok, errors = validate(Path(args.manifest))
    if ok:
        print("POLICY_DEPLOYMENT_GATE=PASS")
        return 0
    print("POLICY_DEPLOYMENT_GATE=BLOCKED", file=sys.stderr)
    for error in errors:
        print(f"- {error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
