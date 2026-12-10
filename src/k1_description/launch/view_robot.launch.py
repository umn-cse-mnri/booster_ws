#!/usr/bin/env python3
"""
Launch the K1 robot description, with optional RViz visualization.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ns_arg = DeclareLaunchArgument(
        'robot_ns',
        default_value='k1_0',
        description='Namespace prefix for robot links and joints'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Launch joint-state GUI and RViz visualization'
    )

    pkg_share = FindPackageShare('k1_description')
    rviz_config = PathJoinSubstitution([pkg_share, 'config', 'view_robot.rviz'])
    use_rviz = LaunchConfiguration('use_rviz')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': open(
                Path(__file__).parent.parent / 'urdf' / 'k1.urdf.xacro'
            ).read(),
            'frame_prefix': [LaunchConfiguration('robot_ns'), '/'],
        }],
        remappings=[
            ('robot_description', 'robot_description'),
        ]
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        parameters=[],
        remappings=[
            ('robot_description', 'robot_description'),
        ],
        condition=IfCondition(use_rviz),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        robot_ns_arg,
        use_rviz_arg,
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz2,
    ])
