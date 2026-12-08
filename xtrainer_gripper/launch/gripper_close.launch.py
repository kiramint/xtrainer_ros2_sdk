"""
一键闭合夹爪 (默认双臂，可选 side:=left|right|both)

用法:
    ros2 launch xtrainer_gripper gripper_close.launch.py
    ros2 launch xtrainer_gripper gripper_close.launch.py side:=right speed:=0.5
    ros2 launch xtrainer_gripper gripper_close.launch.py wait:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    side_arg = DeclareLaunchArgument(
        "side",
        default_value="both",
        description="目标夹爪: both | left | right",
    )
    speed_arg = DeclareLaunchArgument(
        "speed",
        default_value="1.0",
        description="合爪速度 (0.0~1.0)",
    )
    wait_arg = DeclareLaunchArgument(
        "wait",
        default_value="false",
        description="是否阻塞等待到位 (true | false)",
    )

    return LaunchDescription([
        side_arg,
        speed_arg,
        wait_arg,
        Node(
            package="xtrainer_gripper",
            executable="gripper_close_arms",
            name="gripper_close_arms",
            output="screen",
            parameters=[{
                "side": LaunchConfiguration("side"),
                "speed": LaunchConfiguration("speed"),
                "wait": LaunchConfiguration("wait"),
            }],
        ),
    ])
