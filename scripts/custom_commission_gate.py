#!/usr/bin/env python3
"""Offline Stage-6 graduated Custom commissioning gate."""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass


@dataclass(frozen=True)
class CommissionLimits:
    forward_m_s: float = 0.0
    lateral_m_s: float = 0.0
    yaw_rad_s: float = 0.0

    def __post_init__(self):
        for name, value in (
            ("forward_m_s", self.forward_m_s),
            ("lateral_m_s", self.lateral_m_s),
            ("yaw_rad_s", self.yaw_rad_s),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and nonnegative")


def evaluate_commission_command(
    vx: float,
    vy: float,
    wz: float,
    limits: CommissionLimits,
) -> tuple[bool, list[str]]:
    errors: list[str] = []
    command = {"vx": vx, "vy": vy, "wz": wz}
    for name, value in command.items():
        if not math.isfinite(value):
            errors.append(f"{name} must be finite")

    if not errors:
        if abs(vx) > limits.forward_m_s:
            errors.append(f"vx {vx:.6g} exceeds commissioned limit {limits.forward_m_s:.6g}")
        if abs(vy) > limits.lateral_m_s:
            errors.append(f"vy {vy:.6g} exceeds commissioned limit {limits.lateral_m_s:.6g}")
        if abs(wz) > limits.yaw_rad_s:
            errors.append(f"wz {wz:.6g} exceeds commissioned limit {limits.yaw_rad_s:.6g}")

    return not errors, errors


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--forward-limit", type=float, default=0.0)
    parser.add_argument("--lateral-limit", type=float, default=0.0)
    parser.add_argument("--yaw-limit", type=float, default=0.0)
    args = parser.parse_args()

    limits = CommissionLimits(args.forward_limit, args.lateral_limit, args.yaw_limit)
    ok, errors = evaluate_commission_command(args.vx, args.vy, args.wz, limits)
    if ok:
        print("CUSTOM_COMMISSION_COMMAND=ALLOW")
        return 0

    print("CUSTOM_COMMISSION_COMMAND=BLOCK", file=sys.stderr)
    for error in errors:
        print(f"- {error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
