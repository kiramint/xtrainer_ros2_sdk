#!/usr/bin/env python3
"""
一键进入机械臂拖拽示教模式脚本 (需机械臂已处于使能态)

Usage:
    ros2 run xtrainer_control drag_arms
    ros2 run xtrainer_control drag_arms --ros-args -p arm:=Arm1
"""
import sys

from xtrainer_control.robot_control import run_cli_action


def _action(node, ctrl, namespaces, timeout):
    node.get_logger().info(f"Starting drag teaching mode on arms: {namespaces}")
    ok = ctrl.start_drag_all(namespaces=namespaces, timeout=timeout)
    if ok:
        node.get_logger().info("All arms entered drag teaching mode")
    else:
        node.get_logger().error("Some arms failed to enter drag teaching mode!")
    return ok


def main(args=None):
    return run_cli_action("drag_arms", _action, default_timeout=10.0, args=args)


if __name__ == "__main__":
    sys.exit(main())
