#!/usr/bin/env python3
"""Offline launch-profile preflight gate for real K1 deployment."""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass


PROFILES = (
    "default",
    "state-only",
    "prepared-hold",
    "policy-monitor",
    "suspended-policy",
    "custom-policy",
)


@dataclass(frozen=True)
class LaunchProfile:
    profile: str
    hardware: bool
    motion: bool
    prepare: bool
    policy: bool
    monitor: bool
    custom: bool


def evaluate(profile: LaunchProfile) -> tuple[bool, list[str]]:
    errors: list[str] = []
    if profile.profile not in PROFILES:
        errors.append(f"unknown profile: {profile.profile}")

    if profile.motion and not profile.hardware:
        errors.append("motion requires hardware=true")
    if profile.prepare and not profile.motion:
        errors.append("prepare requires motion=true")
    if profile.custom and not profile.motion:
        errors.append("custom requires motion=true")
    if profile.custom and profile.monitor:
        errors.append("custom and policy monitor cannot be enabled together")
    if profile.monitor and not profile.policy:
        errors.append("policy monitor requires policy=true")
    if profile.policy and not profile.hardware:
        errors.append("policy node requires hardware=true")

    if profile.profile == "default" and any(
        (profile.hardware, profile.motion, profile.prepare,
         profile.policy, profile.monitor, profile.custom)
    ):
        errors.append("default profile must disable all hardware features")

    if profile.profile == "state-only" and (
        not profile.hardware or profile.motion or profile.prepare
        or profile.policy or profile.monitor or profile.custom
    ):
        errors.append("state-only requires hardware=true and all other features false")

    if profile.profile == "prepared-hold" and (
        not profile.hardware or not profile.motion or not profile.prepare
        or profile.policy or profile.monitor or profile.custom
    ):
        errors.append("prepared-hold requires hardware/motion/prepare and no policy/custom")

    if profile.profile == "policy-monitor" and (
        not profile.hardware or profile.motion or profile.prepare
        or not profile.policy or not profile.monitor or profile.custom
    ):
        errors.append("policy-monitor requires hardware/policy/monitor and no motion/custom")

    if profile.profile == "suspended-policy" and (
        not profile.hardware or not profile.motion or not profile.prepare
        or not profile.policy or profile.monitor or profile.custom
    ):
        errors.append("suspended-policy requires hardware/motion/prepare/policy and no custom/monitor")

    if profile.profile == "custom-policy" and (
        not profile.hardware or not profile.motion or not profile.prepare
        or not profile.policy or profile.monitor or not profile.custom
    ):
        errors.append("custom-policy requires hardware/motion/prepare/policy/custom and no monitor")

    return not errors, errors


def parse_bool(value: str) -> bool:
    normalized = value.strip().lower()
    if normalized not in ("true", "false"):
        raise ValueError(f"boolean must be true or false, got {value!r}")
    return normalized == "true"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", required=True)
    parser.add_argument("--hardware", required=True)
    parser.add_argument("--motion", required=True)
    parser.add_argument("--prepare", required=True)
    parser.add_argument("--policy", required=True)
    parser.add_argument("--monitor", required=True)
    parser.add_argument("--custom", required=True)
    args = parser.parse_args()

    try:
        profile = LaunchProfile(
            args.profile,
            parse_bool(args.hardware),
            parse_bool(args.motion),
            parse_bool(args.prepare),
            parse_bool(args.policy),
            parse_bool(args.monitor),
            parse_bool(args.custom),
        )
    except ValueError as exc:
        print("REAL_LAUNCH_PREFLIGHT=BLOCK", file=sys.stderr)
        print(f"- {exc}", file=sys.stderr)
        return 1

    ok, errors = evaluate(profile)
    if ok:
        print("REAL_LAUNCH_PREFLIGHT=PASS")
        return 0

    print("REAL_LAUNCH_PREFLIGHT=BLOCK", file=sys.stderr)
    for error in errors:
        print(f"- {error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
