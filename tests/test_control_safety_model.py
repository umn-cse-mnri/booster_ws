import importlib.util
from pathlib import Path
import sys

import pytest


SAFETY_MODEL = (
    Path(__file__).resolve().parents[1]
    / "src/k1_control/k1_control/offline_safety_model.py"
)
spec = importlib.util.spec_from_file_location("offline_safety_model", SAFETY_MODEL)
assert spec is not None and spec.loader is not None
safety_model = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = safety_model
spec.loader.exec_module(safety_model)

RobotMode = safety_model.RobotMode
FakeModeService = safety_model.FakeModeService
OfflineModeTracker = safety_model.OfflineModeTracker
SafetyLimits = safety_model.SafetyLimits


def make_limits():
    return SafetyLimits(max_low_state_age_s=0.1, max_command_age_s=0.1)


def confirmed_custom_mode():
    tracker = OfflineModeTracker()
    service = FakeModeService([RobotMode.CUSTOM])
    tracker.begin_mode_request(RobotMode.CUSTOM)
    tracker.observe_mode(service.request_mode(RobotMode.CUSTOM))
    assert service.requests == [RobotMode.CUSTOM]
    assert tracker.is_confirmed(RobotMode.CUSTOM)
    return tracker


def test_mode_request_waits_for_matching_fake_report():
    tracker = OfflineModeTracker()
    service = FakeModeService([RobotMode.WALKING])

    tracker.begin_mode_request(RobotMode.CUSTOM)
    tracker.observe_mode(service.request_mode(RobotMode.CUSTOM))
    assert tracker.pending_mode is RobotMode.CUSTOM
    assert not tracker.is_confirmed(RobotMode.CUSTOM)

    tracker.observe_mode(RobotMode.CUSTOM)

    assert tracker.is_confirmed(RobotMode.CUSTOM)


def test_unconfirmed_mode_cannot_be_requested_again():
    tracker = OfflineModeTracker()
    tracker.begin_mode_request(RobotMode.CUSTOM)

    with pytest.raises(RuntimeError, match="awaiting confirmation"):
        tracker.begin_mode_request(RobotMode.DAMPING)


def test_safety_gate_allows_only_fresh_upright_confirmed_inputs():
    decision = safety_model.evaluate_safety(
        now=10.0,
        low_state_received_at=9.95,
        projected_gravity_z=-1.0,
        command_received_at=9.98,
        mode_tracker=confirmed_custom_mode(),
        required_mode=RobotMode.CUSTOM,
        limits=make_limits(),
    )

    assert decision.checks_passed
    assert decision.blockers == ()


def test_safety_gate_accepts_exact_configured_age_and_posture_boundaries():
    limits = SafetyLimits(
        max_low_state_age_s=0.125,
        max_command_age_s=0.125,
    )
    decision = safety_model.evaluate_safety(
        now=10.0,
        low_state_received_at=9.875,
        projected_gravity_z=-0.5,
        command_received_at=9.875,
        mode_tracker=confirmed_custom_mode(),
        required_mode=RobotMode.CUSTOM,
        limits=limits,
    )

    assert decision.checks_passed


@pytest.mark.parametrize(
    ("inputs", "blocker"),
    [
        ({"low_state_received_at": 9.0}, "low_state_stale"),
        ({"low_state_received_at": None}, "low_state_missing"),
        ({"projected_gravity_z": -0.49}, "posture_not_upright"),
        ({"projected_gravity_z": float("nan")}, "projected_gravity_invalid"),
        ({"command_received_at": 9.0}, "command_stale"),
        ({"command_received_at": None}, "command_missing"),
        ({"mode_tracker": OfflineModeTracker()}, "custom_mode_unconfirmed"),
    ],
)
def test_safety_gate_blocks_stale_or_unconfirmed_inputs(inputs, blocker):
    values = {
        "now": 10.0,
        "low_state_received_at": 9.95,
        "projected_gravity_z": -1.0,
        "command_received_at": 9.98,
        "mode_tracker": confirmed_custom_mode(),
        "required_mode": RobotMode.CUSTOM,
        "limits": make_limits(),
    }
    values.update(inputs)

    decision = safety_model.evaluate_safety(**values)

    assert not decision.checks_passed
    assert blocker in decision.blockers


def test_pre_custom_checks_can_be_evaluated_in_confirmed_prepare_mode():
    tracker = OfflineModeTracker()
    tracker.observe_mode(RobotMode.PREPARE)

    decision = safety_model.evaluate_safety(
        now=10.0,
        low_state_received_at=9.95,
        projected_gravity_z=-1.0,
        command_received_at=9.98,
        mode_tracker=tracker,
        required_mode=RobotMode.PREPARE,
        limits=make_limits(),
    )

    assert decision.checks_passed

    tracker.begin_mode_request(RobotMode.CUSTOM)
    tracker.observe_mode(RobotMode.WALKING)
    pending = safety_model.evaluate_safety(
        now=10.0,
        low_state_received_at=9.95,
        projected_gravity_z=-1.0,
        command_received_at=9.98,
        mode_tracker=tracker,
        required_mode=RobotMode.CUSTOM,
        limits=make_limits(),
    )

    assert not pending.checks_passed
    assert "custom_mode_unconfirmed" in pending.blockers


@pytest.mark.parametrize(
    ("max_state_age", "max_command_age"),
    [(0.0, 0.1), (0.1, float("inf"))],
)
def test_limits_reject_nonpositive_or_nonfinite_timeouts(max_state_age, max_command_age):
    with pytest.raises(ValueError):
        SafetyLimits(
            max_low_state_age_s=max_state_age,
            max_command_age_s=max_command_age,
        )


def test_safety_model_has_no_ros_sdk_or_actuation_integration():
    source = SAFETY_MODEL.read_text()

    assert "rclpy" not in source
    assert "booster.robot" not in source
    assert "ChannelPublisher" not in source
    assert "ChangeMode" not in source
