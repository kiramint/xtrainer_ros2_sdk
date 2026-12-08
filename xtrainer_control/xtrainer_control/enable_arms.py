#!/usr/bin/env python3
"""
一键使能双臂脚本 — 可作为 ROS2 Node 运行

Usage:
    ros2 run xtrainer_control enable_arms
    ros2 run xtrainer_control enable_arms --ros-args -p arm:=Arm1
    ros2 run xtrainer_control enable_arms --ros-args -p namespaces:="['Arm1']" -p timeout:=90.0
"""
import sys

from xtrainer_control.robot_control import run_cli_action


def _action(node, ctrl, namespaces, timeout):
    node.get_logger().info(f"Enabling arms: {namespaces} (timeout={timeout}s each)")
    ok = ctrl.enable_all(namespaces=namespaces, timeout=timeout, exit_drag=True)
    if ok:
        node.get_logger().info("All arms enabled successfully")
    else:
        node.get_logger().error("Some arms failed to enable")
    return ok


def main(args=None):
    return run_cli_action("enable_arms", _action, default_timeout=90.0, args=args)


if __name__ == "__main__":
    sys.exit(main())
