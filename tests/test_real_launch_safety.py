"""Static safety guards for the real-robot and control build paths.

These tests intentionally do not import or execute ROS launch actions.
"""
import ast
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REAL_LAUNCH = ROOT / "src/k1_bringup/launch/real.launch.py"
BRINGUP_SETUP = ROOT / "src/k1_bringup/setup.py"
CONTROL_CMAKE = ROOT / "src/k1_control/CMakeLists.txt"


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


def test_bringup_package_installs_sim_validate_launch():
    setup_text = BRINGUP_SETUP.read_text()
    assert "launch/sim_validate.launch.py" in setup_text


def test_control_sdk_dependency_is_conditional():
    cmake_text = CONTROL_CMAKE.read_text()
    assert "if(IS_DIRECTORY \"${BOOSTER_SDK_INCLUDE}\" AND EXISTS \"${BOOSTER_SDK_LIB}\")" in cmake_text
    assert "message(FATAL_ERROR" not in cmake_text


def test_description_launch_uses_substitution_composition():
    view_launch = ROOT / "src/k1_description/launch/view_robot.launch.py"
    source = view_launch.read_text()
    assert "LaunchConfiguration('robot_ns') + '/'" not in source
    assert "[LaunchConfiguration('robot_ns'), '/']" in source


def test_real_launch_disables_optional_visualization():
    source = REAL_LAUNCH.read_text()
    assert "'use_rviz': 'false'" in source


def test_real_launch_disables_policy_by_default():
    tree = ast.parse(REAL_LAUNCH.read_text())
    policy_args = [
        call for call in ast.walk(tree)
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Name)
        and call.func.id == "DeclareLaunchArgument"
        and call.args
        and isinstance(call.args[0], ast.Constant)
        and call.args[0].value == "enable_policy"
    ]
    assert len(policy_args) == 1
    default_value = next(
        keyword.value for keyword in policy_args[0].keywords
        if keyword.arg == "default_value"
    )
    assert isinstance(default_value, ast.Constant)
    assert default_value.value == "false"


def test_real_launch_separates_motion_and_custom_activation():
    source = REAL_LAUNCH.read_text()
    assert "DeclareLaunchArgument('enable_motion'" in source
    assert "DeclareLaunchArgument('enable_custom'" in source
    assert "'enable_motion': enable_motion" in source
    assert "'allow_custom': enable_custom" in source


def test_real_bridge_contains_hardware_safety_guards():
    bridge = (ROOT / "src/k1_control/k1_control/sdk_bridge_node.cpp").read_text()
    assert "kPrepare" in bridge
    assert "kCustom" in bridge
    assert "kDamping" in bridge
    assert "low_state_timeout_" in bridge
    assert "command_timeout_" in bridge
    assert "motor_state_serial" in bridge
    assert "SERIAL" in bridge
    assert "imu_pub_" in bridge
    assert "effort_limit_[i]" in bridge
    assert "enable_motion_" in bridge
    assert "allow_custom_" in bridge
    assert "bridge_status_pub_" in bridge
    assert "motion_allowed_pub_" in bridge
    assert "fall_state_sub_" in bridge
    assert "kTopicFallDown" in bridge
    assert "enable_prepare_" in bridge
    assert "prepare_confirmed_" in bridge
    assert "prepare=" in bridge


def test_real_launch_supports_policy_target_monitoring():
    locomotion = (ROOT / "src/k1_locomotion/k1_locomotion/locomotion_node.py").read_text()
    launch = (ROOT / "src/k1_bringup/launch/real.launch.py").read_text()

    assert "monitor_targets_only" in locomotion
    assert "policy_targets" in locomotion
    assert "supervisor_stop" in locomotion
    assert "DeclareLaunchArgument('monitor_policy'" in launch


def test_custom_commissioning_defaults_to_zero_velocity_limits():
    bridge = (ROOT / "src/k1_control/k1_control/sdk_bridge_node.cpp").read_text()
    real_launch = REAL_LAUNCH.read_text()

    assert 'commission_forward_limit", 0.0' in bridge
    assert 'commission_lateral_limit", 0.0' in bridge
    assert 'commission_yaw_limit", 0.0' in bridge
    assert "commission_forward_limit" in real_launch
    assert "commission_lateral_limit" in real_launch
    assert "commission_yaw_limit" in real_launch
