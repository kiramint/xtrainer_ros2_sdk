#!/usr/bin/env python3
"""
一键去使能双臂脚本 — 可作为 ROS2 Node 运行

Usage:
    ros2 run xtrainer_control disable_arms
    ros2 run xtrainer_control disable_arms --ros-args -p arm:=Arm1
"""
import sys

from xtrainer_control.robot_control import run_cli_action


def _action(node, ctrl, namespaces, timeout):
    node.get_logger().info(f"Disabling arms: {namespaces} (timeout={timeout}s each)")
    ok = ctrl.disable_all(namespaces=namespaces, timeout=timeout)
    if ok:
        node.get_logger().info("All arms disabled successfully")
    else:
        node.get_logger().error("Some arms failed to disable!")
    return ok


def main(args=None):
    return run_cli_action("disable_arms", _action, default_timeout=15.0, args=args)


if __name__ == "__main__":
    sys.exit(main())
