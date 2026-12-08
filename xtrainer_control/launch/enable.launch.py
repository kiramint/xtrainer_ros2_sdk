"""
一键使能机械臂 (默认双臂 Arm1 + Arm2)

Usage:
    ros2 launch xtrainer_control enable.launch.py
    ros2 launch xtrainer_control enable.launch.py arm:=Arm1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "arm",
            default_value="both",
            description="目标机械臂: both | Arm1 | Arm2",
        ),
        Node(
            package="xtrainer_control",
            executable="enable_arms",
            name="enable_arms",
            output="screen",
            parameters=[{
                "arm": LaunchConfiguration("arm"),
                "namespaces": ["Arm1", "Arm2"],
            }],
        ),
    ])
