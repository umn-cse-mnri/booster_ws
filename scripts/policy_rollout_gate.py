#!/usr/bin/env python3
"""Offline policy-in-the-loop command gate for K1 rollout validation."""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml


LEG_JOINTS = (
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw",
    "Left_Knee_Pitch", "Left_Ankle_Pitch", "Left_Ankle_Roll",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw",
    "Right_Knee_Pitch", "Right_Ankle_Pitch", "Right_Ankle_Roll",
)

JOINT_LIMITS = {
    "Left_Hip_Pitch": (-2.984, 2.199), "Left_Hip_Roll": (-0.383, 1.553),
    "Left_Hip_Yaw": (-1.029, 1.029), "Left_Knee_Pitch": (0.0, 2.216),
    "Left_Ankle_Pitch": (-0.872, 0.349), "Left_Ankle_Roll": (-0.349, 0.349),
    "Right_Hip_Pitch": (-2.984, 2.199), "Right_Hip_Roll": (-1.553, 0.383),
    "Right_Hip_Yaw": (-1.029, 1.029), "Right_Knee_Pitch": (0.0, 2.216),
    "Right_Ankle_Pitch": (-0.872, 0.349), "Right_Ankle_Roll": (-0.349, 0.349),
}

EFFORT_LIMITS = {
    "hip": 30.0, "knee": 30.0, "ankle": 20.0,
}


@dataclass(frozen=True)
class RolloutGateConfig:
    action_scale: float
    action_clip: float
    max_joint_velocity_rad_s: float = 1.0
    control_dt_s: float = 0.02

    def __post_init__(self):
        for name, value in (
            ("action_scale", self.action_scale),
            ("action_clip", self.action_clip),
            ("max_joint_velocity_rad_s", self.max_joint_velocity_rad_s),
            ("control_dt_s", self.control_dt_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")


def joint_group(name: str) -> str:
    if "Knee" in name:
        return "knee"
    if "Ankle" in name:
        return "ankle"
    return "hip"


def clamp_action_vector(actions: list[float]) -> list[float]:
    if len(actions) != 12:
        raise ValueError(f"actions must contain 12 values, got {len(actions)}")
    return [float(value) for value in actions]


def evaluate_rollout_actions(
    actions_by_step: list[list[float]],
    config: RolloutGateConfig,
    default_positions: dict[str, float] | None = None,
) -> tuple[bool, list[str]]:
    """Gate policy output vectors before they become joint targets."""
    errors: list[str] = []
    defaults = default_positions or {name: 0.0 for name in LEG_JOINTS}

    previous_targets: dict[str, float] | None = None
    for step, raw_actions in enumerate(actions_by_step):
        try:
            actions = clamp_action_vector(raw_actions)
        except ValueError as exc:
            errors.append(f"step {step}: {exc}")
            continue

        targets: dict[str, float] = {}
        for name, action in zip(LEG_JOINTS, actions):
            if not math.isfinite(action):
                errors.append(f"step {step}: {name} action is not finite")
                continue
            if abs(action) > config.action_clip:
                errors.append(
                    f"step {step}: {name} action {action:.6g} exceeds "
                    f"clip +/-{config.action_clip:.6g}")

            target = defaults[name] + config.action_scale * action
            lower, upper = JOINT_LIMITS[name]
            if not lower <= target <= upper:
                errors.append(
                    f"step {step}: {name} target {target:.6g} rad outside "
                    f"[{lower:.6g}, {upper:.6g}]")
            targets[name] = target

        if previous_targets is not None:
            max_delta = config.max_joint_velocity_rad_s * config.control_dt_s
            for name, target in targets.items():
                if abs(target - previous_targets[name]) > max_delta + 1e-9:
                    errors.append(
                        f"step {step}: {name} target rate "
                        f"{abs(target - previous_targets[name]):.6g} rad/step exceeds "
                        f"{max_delta:.6g} rad/step")
        previous_targets = targets

    if not actions_by_step:
        errors.append("rollout contains no policy actions")
    return not errors, errors


def load_manifest(path: Path) -> tuple[dict, list[str]]:
    try:
        manifest = yaml.safe_load(path.read_text()) or {}
    except Exception as exc:
        return {}, [f"cannot read manifest: {exc}"]
    errors: list[str] = []
    if manifest.get("artifact_status") != "ready":
        errors.append("manifest artifact_status is not ready")
    for field_name in ("action_scale", "action_clip"):
        if not isinstance(manifest.get(field_name), (int, float)):
            errors.append(f"manifest field {field_name} must be numeric")
    return manifest, errors


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("manifest", nargs="?", default="models/k1_velocity_policy.yaml")
    parser.add_argument("--max-steps", type=int, default=500)
    args = parser.parse_args()

    manifest, errors = load_manifest(Path(args.manifest))
    if errors:
        print("POLICY_ROLLOUT_GATE=BLOCKED", file=sys.stderr)
        for error in errors:
            print(f"- {error}", file=sys.stderr)
        return 1

    # The placeholder gate intentionally has no real export to roll out. This
    # runner becomes an accepted-input gate once a real policy is supplied.
    print("POLICY_ROLLOUT_GATE=PENDING_REAL_EXPORT")
    print(f"- manifest action_scale={manifest['action_scale']}")
    print(f"- manifest action_clip={manifest['action_clip']}")
    print(f"- rollout steps configured={args.max_steps}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
