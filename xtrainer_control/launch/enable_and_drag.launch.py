"""
一键使能 + 拖拽示教机械臂 (默认双臂 Arm1 + Arm2)

Usage:
    ros2 launch xtrainer_control enable_and_drag.launch.py
    ros2 launch xtrainer_control enable_and_drag.launch.py arm:=Arm1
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
            executable="enable_and_drag",
            name="enable_and_drag",
            output="screen",
            parameters=[{
                "arm": LaunchConfiguration("arm"),
                "namespaces": ["Arm1", "Arm2"],
            }],
        ),
    ])
