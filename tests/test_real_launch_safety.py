"""Static safety guard for the real-robot launch entry point.

This test intentionally does not import or execute ROS launch actions.
"""
import ast
from pathlib import Path


REAL_LAUNCH = (
    Path(__file__).resolve().parents[1]
    / "src/k1_bringup/launch/real.launch.py"
)


def test_hardware_bridge_is_disabled_by_default():
    tree = ast.parse(REAL_LAUNCH.read_text())
    calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]

    hardware_arg = [
        call
        for call in calls
        if isinstance(call.func, ast.Name)
        and call.func.id == "DeclareLaunchArgument"
        and call.args
        and isinstance(call.args[0], ast.Constant)
        and call.args[0].value == "enable_hardware"
    ]
    assert len(hardware_arg) == 1
    default_value = next(
        keyword.value
        for keyword in hardware_arg[0].keywords
        if keyword.arg == "default_value"
    )
    assert isinstance(default_value, ast.Constant)
    assert default_value.value == "false"

    control_include = [
        call
        for call in calls
        if isinstance(call.func, ast.Name)
        and call.func.id == "IncludeLaunchDescription"
        and "FindPackageShare('k1_control')" in ast.unparse(call)
    ]
    assert len(control_include) == 1
    condition = next(
        keyword.value
        for keyword in control_include[0].keywords
        if keyword.arg == "condition"
    )
    assert ast.unparse(condition) == "IfCondition(enable_hardware)"
