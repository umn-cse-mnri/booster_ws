from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    robot_ns = LaunchConfiguration('robot_ns').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    sdk_ip = LaunchConfiguration('sdk_ip').perform(context)
    control_freq = LaunchConfiguration('control_freq').perform(context)
    enable_motion = LaunchConfiguration('enable_motion').perform(context)
    allow_custom = LaunchConfiguration('allow_custom').perform(context)
    enable_prepare = LaunchConfiguration('enable_prepare').perform(context)
    commission_forward_limit = LaunchConfiguration('commission_forward_limit').perform(context)
    commission_lateral_limit = LaunchConfiguration('commission_lateral_limit').perform(context)
    commission_yaw_limit = LaunchConfiguration('commission_yaw_limit').perform(context)

    if mode == 'real':
        bridge_node = Node(
            package='k1_control',
            executable='sdk_bridge',
            name='sdk_bridge_node',
            namespace=robot_ns,
            output='screen',
            parameters=[{
                'robot_ns': robot_ns,
                'sdk_ip': sdk_ip,
                'control_freq': float(control_freq),
                'enable_motion': enable_motion.lower() == 'true',
                'allow_custom': allow_custom.lower() == 'true',
                'enable_prepare': enable_prepare.lower() == 'true',
                'commission_forward_limit': float(commission_forward_limit),
                'commission_lateral_limit': float(commission_lateral_limit),
                'commission_yaw_limit': float(commission_yaw_limit),
            }],
        )
    elif mode == 'mock':
        bridge_node = Node(
            package='k1_control',
            executable='mock_bridge.py',
            name='offline_mock_bridge',
            namespace=robot_ns,
            output='screen',
            parameters=[{'robot_ns': robot_ns}],
        )
    elif mode == 'sim':
        bridge_node = Node(
            package='k1_control',
            executable='sim_bridge',
            name='sim_bridge_node',
            namespace=robot_ns,
            output='screen',
            parameters=[{'robot_ns': robot_ns}],
        )
    else:
        raise ValueError(f"Unsupported control bridge mode: {mode}")

    return [bridge_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ns', default_value='k1_0',
            description='Robot namespace'),
        DeclareLaunchArgument('mode', default_value='sim',
            description='Bridge mode: sim, mock (non-actuating), or real (unverified SDK)'),
        DeclareLaunchArgument('sdk_ip', default_value='192.168.1.100',
            description='Robot SDK IP (real mode only)'),
        DeclareLaunchArgument('control_freq', default_value='50.0',
            description='Control loop frequency (Hz, real mode only)'),
        DeclareLaunchArgument('enable_motion', default_value='false',
            description='Enable explicit motion commands'),
        DeclareLaunchArgument('allow_custom', default_value='false',
            description='Allow custom mode operations'),
        DeclareLaunchArgument('enable_prepare', default_value='false',
            description='Enable the vendor Prepare mode transition'),
        DeclareLaunchArgument('commission_forward_limit', default_value='0.0',
            description='Maximum commissioned forward velocity (Stage 6)'),
        DeclareLaunchArgument('commission_lateral_limit', default_value='0.0',
            description='Maximum commissioned lateral velocity (Stage 6)'),
        DeclareLaunchArgument('commission_yaw_limit', default_value='0.0',
            description='Maximum commissioned yaw velocity (Stage 6)'),
        OpaqueFunction(function=launch_setup),
    ])