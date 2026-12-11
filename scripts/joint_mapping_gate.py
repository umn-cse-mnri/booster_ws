#!/usr/bin/env python3
"""Offline Stage-4 gate for K1 joint/sign/crank mapping calibration."""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass


JOINTS_22 = (
    (0, "AAHead_yaw", "Head_yaw"),
    (1, "Head_pitch", "Head_pitch"),
    (2, "ALeft_Shoulder_Pitch", "Left_Shoulder_Pitch"),
    (3, "Left_Shoulder_Roll", "Left_Shoulder_Roll"),
    (4, "Left_Elbow_Pitch", "Left_Elbow_Pitch"),
    (5, "Left_Elbow_Yaw", "Left_Elbow_Yaw"),
    (6, "ARight_Shoulder_Pitch", "Right_Shoulder_Pitch"),
    (7, "Right_Shoulder_Roll", "Right_Shoulder_Roll"),
    (8, "Right_Elbow_Pitch", "Right_Elbow_Pitch"),
    (9, "Right_Elbow_Yaw", "Right_Elbow_Yaw"),
    (10, "Left_Hip_Pitch", "Left_Hip_Pitch"),
    (11, "Left_Hip_Roll", "Left_Hip_Roll"),
    (12, "Left_Hip_Yaw", "Left_Hip_Yaw"),
    (13, "Left_Knee_Pitch", "Left_Knee_Pitch"),
    (14, "Left_Ankle_Pitch", "CrankUpLeft"),
    (15, "Left_Ankle_Roll", "CrankDownLeft"),
    (16, "Right_Hip_Pitch", "Right_Hip_Pitch"),
    (17, "Right_Hip_Roll", "Right_Hip_Roll"),
    (18, "Right_Hip_Yaw", "Right_Hip_Yaw"),
    (19, "Right_Knee_Pitch", "Right_Knee_Pitch"),
    (20, "Right_Ankle_Pitch", "CrankUpRight"),
    (21, "Right_Ankle_Roll", "CrankDownRight"),
)


@dataclass(frozen=True)
class BenchCalibration:
    urdf_name: str
    sdk_index: int
    commanded_sign: float = 1.0
    feedback_sign: float = 1.0
    displacement_rad: float = 0.0
    verified: bool = False


def evaluate_calibrations(calibrations: list[BenchCalibration]) -> tuple[bool, list[str]]:
    errors: list[str] = []
    by_name = {item.urdf_name: item for item in calibrations}

    if len(calibrations) != 22:
        errors.append(f"expected 22 joint calibrations, got {len(calibrations)}")
    if len(by_name) != len(calibrations):
        errors.append("duplicate URDF joint name in calibration table")

    expected_indices = {urdf_name: sdk_index for sdk_index, urdf_name, _ in JOINTS_22}
    for urdf_name, sdk_index in expected_indices.items():
        item = by_name.get(urdf_name)
        if item is None:
            errors.append(f"missing calibration: {urdf_name}")
            continue
        if item.sdk_index != sdk_index:
            errors.append(f"SDK index mismatch: {urdf_name} got {item.sdk_index}, expected {sdk_index}")
        if item.commanded_sign not in (-1.0, 1.0):
            errors.append(f"invalid commanded sign: {urdf_name}")
        if item.feedback_sign not in (-1.0, 1.0):
            errors.append(f"invalid feedback sign: {urdf_name}")
        if item.displacement_rad != 0.0:
            errors.append(f"calibration displacement must be cleared after bench test: {urdf_name}")
        if not item.verified:
            errors.append(f"not bench-verified: {urdf_name}")

    ankle_names = (
        "Left_Ankle_Pitch", "Left_Ankle_Roll",
        "Right_Ankle_Pitch", "Right_Ankle_Roll",
    )
    for name in ankle_names:
        item = by_name.get(name)
        if item is not None and not item.verified:
            errors.append(f"ankle crank-space verification required: {name}")

    return not errors, errors


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration", help="reserved for a future completed bench calibration record")
    args = parser.parse_args()

    print("JOINT_MAPPING_GATE=PENDING_BENCH_CALIBRATION", file=sys.stderr)
    print("No physical joint command is issued by this gate.", file=sys.stderr)
    print("Supply a supervised calibration record and vendor confirmation before Stage 4 pass.", file=sys.stderr)
    if args.calibration:
        print(f"Calibration record input is not implemented: {args.calibration}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
