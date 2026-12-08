#!/usr/bin/env python3
"""
一键清除双臂报警脚本 — 可作为 ROS2 Node 运行

Usage:
    ros2 run xtrainer_control clear_error
    ros2 run xtrainer_control clear_error --ros-args -p arm:=Arm1
"""
import sys

from xtrainer_control.robot_control import run_cli_action


def _action(node, ctrl, namespaces, timeout):
    node.get_logger().info(f"Clearing error on arms: {namespaces} (timeout={timeout}s each)")
    ok = ctrl.clear_error_all(namespaces=namespaces, timeout=timeout)
    if ok:
        node.get_logger().info("All arms: clear error OK")
    else:
        node.get_logger().error("Some arms failed to clear error!")
    return ok


def main(args=None):
    return run_cli_action("clear_error", _action, default_timeout=10.0, args=args)


if __name__ == "__main__":
    sys.exit(main())
