# `k1_control`

The `mock` mode is an offline, non-actuating contract check. It subscribes to
`/{robot_ns}/joint_commands`, validates position commands, and records them in
memory. It has no SDK import, hardware publisher, or state publisher; it does
not emulate measured robot state or validate physical safety.

After building and sourcing the workspace, run it with:

```bash
ros2 launch k1_control control.launch.py mode:=mock robot_ns:=k1_0
```

Pure contract tests do not require ROS, the SDK, or a robot:

```bash
python3 -m pytest -q tests/test_control_mock_contract.py
```

The `real` mode remains unverified and must not be used to command a physical
robot.
