"""Offline-only model of mode confirmation and pre-motion safety checks.

This module deliberately has no ROS, Booster SDK, or RPC integration.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable


class RobotMode(str, Enum):
    UNKNOWN = "unknown"
    DAMPING = "damping"
    PREPARE = "prepare"
    WALKING = "walking"
    CUSTOM = "custom"


class FakeModeService:
    """Return queued mode observations and record requests; never contacts a robot."""

    def __init__(self, responses: Iterable[RobotMode | None]):
        self._responses = iter(responses)
        self.requests: list[RobotMode] = []

    def request_mode(self, requested_mode: RobotMode) -> RobotMode | None:
        if not isinstance(requested_mode, RobotMode) or requested_mode is RobotMode.UNKNOWN:
            raise ValueError("requested_mode must be a concrete RobotMode")
        self.requests.append(requested_mode)
        return next(self._responses, None)


class OfflineModeTracker:
    """Track whether a requested mode has been confirmed by a fake response."""

    def __init__(self):
        self.reported_mode = RobotMode.UNKNOWN
        self.pending_mode: RobotMode | None = None

    def begin_mode_request(self, requested_mode: RobotMode) -> None:
        if self.pending_mode is not None:
            raise RuntimeError("a mode request is already awaiting confirmation")
        if not isinstance(requested_mode, RobotMode) or requested_mode is RobotMode.UNKNOWN:
            raise ValueError("requested_mode must be a concrete RobotMode")
        self.pending_mode = requested_mode

    def observe_mode(self, reported_mode: RobotMode) -> None:
        if not isinstance(reported_mode, RobotMode):
            raise ValueError("reported_mode must be a RobotMode")
        self.reported_mode = reported_mode
        if reported_mode is self.pending_mode:
            self.pending_mode = None

    def is_confirmed(self, expected_mode: RobotMode) -> bool:
        return (
            self.pending_mode is None
            and self.reported_mode is expected_mode
        )


@dataclass(frozen=True)
class SafetyLimits:
    max_low_state_age_s: float
    max_command_age_s: float
    max_projected_gravity_z: float = -0.5

    def __post_init__(self):
        for name, value in (
            ("max_low_state_age_s", self.max_low_state_age_s),
            ("max_command_age_s", self.max_command_age_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be a finite positive duration")
        if (
            not math.isfinite(self.max_projected_gravity_z)
            or self.max_projected_gravity_z >= 0.0
        ):
            raise ValueError("max_projected_gravity_z must be finite and negative")


@dataclass(frozen=True)
class SafetyDecision:
    checks_passed: bool
    blockers: tuple[str, ...]


def _check_freshness(
    *,
    now: float,
    received_at: float | None,
    max_age_s: float,
    missing_reason: str,
    stale_reason: str,
) -> str | None:
    if received_at is None:
        return missing_reason
    if not math.isfinite(received_at) or received_at > now:
        return f"{stale_reason}_invalid_timestamp"
    if now - received_at > max_age_s:
        return stale_reason
    return None


def evaluate_safety(
    *,
    now: float,
    low_state_received_at: float | None,
    projected_gravity_z: float | None,
    command_received_at: float | None,
    mode_tracker: OfflineModeTracker,
    required_mode: RobotMode,
    limits: SafetyLimits,
) -> SafetyDecision:
    """Return blockers for offline review; this function never initiates actions."""
    if not isinstance(required_mode, RobotMode) or required_mode is RobotMode.UNKNOWN:
        raise ValueError("required_mode must be a concrete RobotMode")
    blockers = []
    if not math.isfinite(now):
        return SafetyDecision(False, ("invalid_clock",))

    low_state_blocker = _check_freshness(
        now=now,
        received_at=low_state_received_at,
        max_age_s=limits.max_low_state_age_s,
        missing_reason="low_state_missing",
        stale_reason="low_state_stale",
    )
    if low_state_blocker:
        blockers.append(low_state_blocker)

    if projected_gravity_z is None:
        blockers.append("projected_gravity_missing")
    elif not math.isfinite(projected_gravity_z):
        blockers.append("projected_gravity_invalid")
    elif projected_gravity_z > limits.max_projected_gravity_z:
        blockers.append("posture_not_upright")

    if not mode_tracker.is_confirmed(required_mode):
        blockers.append(f"{required_mode.value}_mode_unconfirmed")

    command_blocker = _check_freshness(
        now=now,
        received_at=command_received_at,
        max_age_s=limits.max_command_age_s,
        missing_reason="command_missing",
        stale_reason="command_stale",
    )
    if command_blocker:
        blockers.append(command_blocker)

    return SafetyDecision(not blockers, tuple(blockers))
