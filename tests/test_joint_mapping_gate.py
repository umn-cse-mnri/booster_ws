import importlib.util
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/joint_mapping_gate.py"
spec = importlib.util.spec_from_file_location("joint_mapping_gate", SCRIPT)
assert spec is not None and spec.loader is not None
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)


def verified_calibration():
    return [
        module.BenchCalibration(
            urdf_name=urdf_name,
            sdk_index=sdk_index,
            commanded_sign=1.0,
            feedback_sign=1.0,
            displacement_rad=0.0,
            verified=True,
        )
        for sdk_index, urdf_name, _ in module.JOINTS_22
    ]


def test_all_verified_joints_pass_offline_mapping_gate():
    ok, errors = module.evaluate_calibrations(verified_calibration())

    assert ok, errors


def test_missing_joint_calibration_is_blocked():
    calibrations = verified_calibration()[:-1]

    ok, errors = module.evaluate_calibrations(calibrations)

    assert not ok
    assert any("missing calibration" in error or "expected 22" in error for error in errors)


def test_wrong_sdk_index_is_blocked():
    calibrations = verified_calibration()
    calibrations[14] = module.BenchCalibration(
        urdf_name="Left_Ankle_Pitch", sdk_index=15, verified=True
    )

    ok, errors = module.evaluate_calibrations(calibrations)

    assert not ok
    assert any("SDK index mismatch" in error for error in errors)


def test_unverified_ankle_crank_mapping_is_blocked():
    calibrations = verified_calibration()
    calibrations[14] = module.BenchCalibration(
        urdf_name="Left_Ankle_Pitch", sdk_index=14, verified=False
    )

    ok, errors = module.evaluate_calibrations(calibrations)

    assert not ok
    assert any("ankle crank-space" in error for error in errors)


def test_bridge_source_contains_verified_joint_and_crank_mappings():
    source = (
        ROOT / "src/k1_control/k1_control/sdk_bridge_node.cpp"
    ).read_text()

    assert '"Left_Ankle_Pitch"' in source
    assert 'kCrankUpLeft' in source
    assert '"Left_Ankle_Roll"' in source
    assert 'kCrankDownLeft' in source
    assert 'kCrankUpRight' in source
    assert 'kCrankDownRight' in source
