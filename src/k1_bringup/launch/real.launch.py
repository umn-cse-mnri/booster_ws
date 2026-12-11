#!/usr/bin/env python3
"""
Real robot bringup — Booster K1 via booster_robotics_sdk.

Usage:
  This launch is not a validated hardware deployment path.
  Hardware is disabled unless enable_hardware:=true is explicitly passed.

Prerequisites:
  - See guide_real.md and docs/k1_ros_deployment_plan.md.

Launches:
  1. k1_description: robot_state_publisher (URDF)
  2. k1_locomotion: locomotion_node (policy inference)
  3. k1_control: hardware bridge, only when explicitly enabled
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition


def generate_launch_description():
    robot_ns = LaunchConfiguration('robot_ns')
    sdk_ip = LaunchConfiguration('sdk_ip')
    policy_path = LaunchConfiguration('policy_path')
    use_wbc = LaunchConfiguration('use_wbc')
    control_freq = LaunchConfiguration('control_freq')
    enable_hardware = LaunchConfiguration('enable_hardware')
    enable_policy = LaunchConfiguration('enable_policy')
    enable_custom = LaunchConfiguration('enable_custom')
    enable_motion = LaunchConfiguration('enable_motion')
    enable_prepare = LaunchConfiguration('enable_prepare')
    monitor_policy = LaunchConfiguration('monitor_policy')
    commission_forward_limit = LaunchConfiguration('commission_forward_limit')
    commission_lateral_limit = LaunchConfiguration('commission_lateral_limit')
    commission_yaw_limit = LaunchConfiguration('commission_yaw_limit')
    profile = LaunchConfiguration('profile')

    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='k1_0',
            description='Robot namespace (k1_0..k1_5 for fleet)'),
        DeclareLaunchArgument('enable_hardware', default_value='false',
            description='Enable the unverified real-robot bridge (unsafe; default is disabled)'),
        DeclareLaunchArgument('sdk_ip', default_value='192.168.1.100',
            description='Robot SDK IP address (on WiFi)'),
        DeclareLaunchArgument('policy_path', default_value='models/k1_velocity_policy.pt',
            description='Path to TorchScript locomotion policy'),
        DeclareLaunchArgument('use_wbc', default_value='false',
            description='Enable whole-body controller (k1_wbc)'),
        DeclareLaunchArgument('control_freq', default_value='50.0',
            description='Control loop frequency (Hz)'),
        DeclareLaunchArgument('enable_policy', default_value='false',
            description='Enable locomotion policy inference (requires PyTorch and a valid policy)'),
        DeclareLaunchArgument('enable_custom', default_value='false',
            description='Enable custom mode (requires additional configuration)'),
        DeclareLaunchArgument('enable_motion', default_value='false',
            description='Enable low-level motion commands (requires enable_hardware=true)'),
        DeclareLaunchArgument('enable_prepare', default_value='false',
            description='Enable the vendor Prepare mode transition'),
        DeclareLaunchArgument('monitor_policy', default_value='false',
            description='Run policy inference without publishing joint_commands'),
        DeclareLaunchArgument('commission_forward_limit', default_value='0.0',
            description='Maximum commissioned forward velocity'),
        DeclareLaunchArgument('commission_lateral_limit', default_value='0.0',
            description='Maximum commissioned lateral velocity'),
        DeclareLaunchArgument('commission_yaw_limit', default_value='0.0',
            description='Maximum commissioned yaw velocity'),
        DeclareLaunchArgument('profile', default_value='default',
            description='Staged launch profile: default, state-only, prepared-hold, policy-monitor, suspended-policy, custom-policy'),
        OpaqueFunction(function=launch_preflight),

        # Safety warning
        LogInfo(msg=""),
        LogInfo(msg="=" * 70),
        LogInfo(msg="REAL ROBOT BRINGUP IS NOT VALIDATED"),
        LogInfo(msg="Hardware bridge is disabled unless enable_hardware:=true."),
        LogInfo(msg="Do not enable it for physical-robot operation."),
        LogInfo(msg="=" * 70),
        LogInfo(msg=""),

        # 1. Robot description (URDF + robot_state_publisher)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('k1_description'), 'launch', 'view_robot.launch.py'])
            ]),
            launch_arguments={'robot_ns': robot_ns, 'use_rviz': 'false'}.items(),
        ),

        # 2. SDK bridge (ROS2 JointCommand → booster_robotics_sdk → real robot)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('k1_control'), 'launch', 'control.launch.py'])
            ]),
            launch_arguments={
                'robot_ns': robot_ns,
                'sdk_ip': sdk_ip,
                'mode': 'real',  # tells control.launch.py to use sdk_bridge_node
                'control_freq': control_freq,
                'enable_motion': enable_motion,
                'allow_custom': enable_custom,
                'enable_prepare': enable_prepare,
                'commission_forward_limit': commission_forward_limit,
                'commission_lateral_limit': commission_lateral_limit,
                'commission_yaw_limit': commission_yaw_limit,
            }.items(),
            condition=IfCondition(enable_hardware),
        ),

        # 3. Locomotion policy node
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('k1_locomotion'), 'launch', 'locomotion.launch.py'])
            ]),
            launch_arguments={
                'robot_ns': robot_ns,
                'policy_path': policy_path,
                'control_freq': control_freq,
                'command_type': 'k1_interfaces/JointCommand',
                'imu_topic': 'imu',
                'odom_topic': '',
                'action_scale': '1.0',
                'monitor_targets_only': monitor_policy,
            }.items(),
            condition=IfCondition(enable_policy),
        ),

        # 4. Optional: Whole-body controller
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('k1_wbc'), 'launch', 'wbc.launch.py'])
            ]),
            launch_arguments={'robot_ns': robot_ns}.items(),
            condition=IfCondition(use_wbc),
        ),
    ])


def launch_preflight(context, *args, **kwargs):
    profile = LaunchConfiguration('profile').perform(context)
    hardware = LaunchConfiguration('enable_hardware').perform(context).lower() == 'true'
    motion = LaunchConfiguration('enable_motion').perform(context).lower() == 'true'
    prepare = LaunchConfiguration('enable_prepare').perform(context).lower() == 'true'
    policy = LaunchConfiguration('enable_policy').perform(context).lower() == 'true'
    monitor = LaunchConfiguration('monitor_policy').perform(context).lower() == 'true'
    custom = LaunchConfiguration('enable_custom').perform(context).lower() == 'true'

    values = (hardware, motion, prepare, policy, monitor, custom)
    profile_rules = {
        'default': lambda v: not any(v),
        'state-only': lambda v: v == (True, False, False, False, False, False),
        'prepared-hold': lambda v: v == (True, True, True, False, False, False),
        'policy-monitor': lambda v: v == (True, False, False, True, True, False),
        'suspended-policy': lambda v: v == (True, True, True, True, False, False),
        'custom-policy': lambda v: v == (True, True, True, True, False, True),
    }
    if profile not in profile_rules:
        raise RuntimeError(f"unknown real launch profile: {profile}")
    if not profile_rules[profile](values):
        raise RuntimeError(
            f"REAL_LAUNCH_PREFLIGHT=BLOCK profile={profile} "
            "does not match staged hardware/motion/prepare/policy/monitor/custom values")
    return []