"""
一键退出拖拽示教模式 (默认双臂 Arm1 + Arm2)

Usage:
    ros2 launch xtrainer_control stop_drag.launch.py
    ros2 launch xtrainer_control stop_drag.launch.py arm:=Arm1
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
            executable="stop_drag_arms",
            name="stop_drag_arms",
            output="screen",
            parameters=[{
                "arm": LaunchConfiguration("arm"),
                "namespaces": ["Arm1", "Arm2"],
            }],
        ),
    ])
