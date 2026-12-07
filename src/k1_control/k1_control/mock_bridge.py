#!/usr/bin/env python3
"""Non-actuating ROS command recorder for offline bridge-contract checks."""

from dataclasses import dataclass
import math


K1_JOINT_ORDER = (
    "AAHead_yaw", "Head_pitch",
    "ALeft_Shoulder_Pitch", "Left_Shoulder_Roll", "Left_Elbow_Pitch", "Left_Elbow_Yaw",
    "ARight_Shoulder_Pitch", "Right_Shoulder_Roll", "Right_Elbow_Pitch", "Right_Elbow_Yaw",
    "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw",
    "Left_Knee_Pitch", "Left_Ankle_Pitch", "Left_Ankle_Roll",
    "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw",
    "Right_Knee_Pitch", "Right_Ankle_Pitch", "Right_Ankle_Roll",
)


@dataclass(frozen=True)
class MockJointCommand:
    joint_names: tuple[str, ...]
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    efforts: tuple[float, ...]
    control_mode: int


def _finite_values(field_name: str, values: tuple[float, ...]) -> tuple[float, ...]:
    result = []
    for index, value in enumerate(values):
        try:
            numeric_value = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{field_name}[{index}] is not numeric") from exc
        if not math.isfinite(numeric_value):
            raise ValueError(f"{field_name}[{index}] must be finite")
        result.append(numeric_value)
    return tuple(result)


def validate_position_command(message) -> MockJointCommand:
    """Validate a ROS-compatible JointCommand without importing ROS or the SDK."""
    names = tuple(message.joint_names)
    if not names:
        raise ValueError("joint_names must not be empty")
    if len(names) != len(message.positions):
        raise ValueError("joint_names and positions must have equal lengths")
    if len(set(names)) != len(names):
        raise ValueError("joint_names must not contain duplicates")

    unknown_names = sorted(set(names) - set(K1_JOINT_ORDER))
    if unknown_names:
        raise ValueError(f"unsupported joint name(s): {', '.join(unknown_names)}")
    if message.control_mode != 0:
        raise ValueError("offline mock accepts position control_mode=0 only")

    positions = _finite_values("positions", tuple(message.positions))
    optional_fields = {}
    for field_name in ("velocities", "efforts"):
        values = tuple(getattr(message, field_name, ()))
        if values and len(values) != len(names):
            raise ValueError(f"{field_name} must be empty or match joint_names length")
        optional_fields[field_name] = _finite_values(field_name, values)

    return MockJointCommand(
        joint_names=names,
        positions=positions,
        velocities=optional_fields["velocities"],
        efforts=optional_fields["efforts"],
        control_mode=message.control_mode,
    )


class OfflineMockBridge:
    """Accept and record commands in memory; never publishes or actuates."""

    def __init__(self):
        self._commands = []

    @property
    def commands(self) -> tuple[MockJointCommand, ...]:
        return tuple(self._commands)

    def receive(self, message) -> MockJointCommand:
        command = validate_position_command(message)
        self._commands.append(command)
        return command


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from k1_interfaces.msg import JointCommand

    class MockBridgeNode(Node):
        def __init__(self):
            super().__init__("offline_mock_bridge")
            robot_ns = self.declare_parameter("robot_ns", "k1_0").value
            self._bridge = OfflineMockBridge()
            self._subscription = self.create_subscription(
                JointCommand,
                f"/{robot_ns}/joint_commands",
                self._command_callback,
                10,
            )
            self.get_logger().info(
                f"Offline mock listening on /{robot_ns}/joint_commands; "
                "commands are recorded in memory only"
            )

        def _command_callback(self, message):
            try:
                command = self._bridge.receive(message)
            except ValueError as exc:
                self.get_logger().warning(f"Rejected mock command: {exc}")
                return
            self.get_logger().debug(
                f"Recorded {len(command.joint_names)} position targets"
            )

    rclpy.init(args=args)
    node = MockBridgeNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
