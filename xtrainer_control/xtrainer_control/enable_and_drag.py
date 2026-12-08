#!/usr/bin/env python3
"""
使能 + 拖拽示教双臂脚本 — 可作为 ROS2 Node 运行

Usage:
    ros2 run xtrainer_control enable_and_drag
    ros2 run xtrainer_control enable_and_drag --ros-args -p arm:=Arm1
"""
import sys

from xtrainer_control.robot_control import run_cli_action


def _action(node, ctrl, namespaces, timeout):
    node.get_logger().info(f"Enabling + starting drag on arms: {namespaces} (timeout={timeout}s each)")
    all_ok = True
    for ns in namespaces:
        if not ctrl.enable_arm(ns, timeout=timeout, exit_drag=False):
            all_ok = False
            continue
        node.get_logger().info(f"[{ns}] Opening drag teaching mode ...")
        if not ctrl.start_drag(ns, timeout=10.0):
            all_ok = False
            continue
        node.get_logger().info(f"[{ns}] Drag teaching mode ON")

    if all_ok:
        node.get_logger().info("All arms: enable + drag-teaching OK")
    else:
        node.get_logger().error("Some arms failed to enter drag-teaching mode!")
    return all_ok


def main(args=None):
    return run_cli_action("enable_and_drag", _action, default_timeout=90.0, args=args)


if __name__ == "__main__":
    sys.exit(main())
