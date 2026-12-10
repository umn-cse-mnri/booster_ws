from dataclasses import dataclass, field
import importlib.util
from pathlib import Path
import sys

import pytest


MOCK_BRIDGE = (
    Path(__file__).resolve().parents[1]
    / "src/k1_control/k1_control/mock_bridge.py"
)
spec = importlib.util.spec_from_file_location("offline_mock_bridge", MOCK_BRIDGE)
assert spec is not None and spec.loader is not None
mock_bridge = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = mock_bridge
spec.loader.exec_module(mock_bridge)


@dataclass
class JointCommand:
    joint_names: list[str]
    positions: list[float]
    velocities: list[float] = field(default_factory=list)
    efforts: list[float] = field(default_factory=list)
    control_mode: int = 0


def test_mock_records_a_valid_leg_position_command_without_reordering():
    names = [
        "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw",
        "Left_Knee_Pitch", "Left_Ankle_Pitch", "Left_Ankle_Roll",
        "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw",
        "Right_Knee_Pitch", "Right_Ankle_Pitch", "Right_Ankle_Roll",
    ]
    positions = [index / 100.0 for index in range(len(names))]
    bridge = mock_bridge.OfflineMockBridge()

    recorded = bridge.receive(JointCommand(names, positions))

    assert recorded.joint_names == tuple(names)
    assert recorded.positions == tuple(positions)
    assert bridge.commands == (recorded,)


@pytest.mark.parametrize(
    ("message", "error"),
    [
        (JointCommand(["Left_Hip_Pitch"], []), "equal lengths"),
        (JointCommand(["Left_Hip_Pitch", "Left_Hip_Pitch"], [0.0, 0.1]), "duplicates"),
        (JointCommand(["unknown_joint"], [0.0]), "unsupported joint"),
        (JointCommand(["Left_Hip_Pitch"], [float("nan")]), "finite"),
        (JointCommand(["Left_Hip_Pitch"], [0.0], control_mode=1), "position control_mode"),
    ],
)
def test_mock_rejects_invalid_commands_without_recording(message, error):
    bridge = mock_bridge.OfflineMockBridge()

    with pytest.raises(ValueError, match=error):
        bridge.receive(message)

    assert bridge.commands == ()


def test_optional_fields_must_be_empty_or_match_joint_count():
    message = JointCommand(
        ["Left_Hip_Pitch", "Right_Hip_Pitch"],
        [0.0, 0.1],
        velocities=[0.0],
    )

    with pytest.raises(ValueError, match="velocities"):
        mock_bridge.validate_position_command(message)


def test_mock_launch_uses_the_installed_mock_executable():
    root = Path(__file__).resolve().parents[1]
    launch_source = (root / "src/k1_control/launch/control.launch.py").read_text()
    cmake_source = (root / "src/k1_control/CMakeLists.txt").read_text()

    assert "elif mode == 'mock':" in launch_source
    assert "executable='mock_bridge.py'" in launch_source
    assert "k1_control/mock_bridge.py" in cmake_source


def test_mock_source_has_no_hardware_publisher_or_low_command():
    source = MOCK_BRIDGE.read_text()

    assert "ChannelPublisher" not in source
    assert "LowCmd" not in source
    assert ".publish(" not in source
