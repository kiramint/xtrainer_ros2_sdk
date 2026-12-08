#!/usr/bin/env python3
"""
一键闭合夹爪 (默认双臂，支持 side:=left|right|both)

用法:
    ros2 run xtrainer_gripper gripper_close_arms
    ros2 run xtrainer_gripper gripper_close_arms --ros-args -p side:=right -p speed:=0.5
    ros2 run xtrainer_gripper gripper_close_arms --ros-args -p wait:=true
"""

import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from xtrainer_gripper.gripper_control import GripperController, resolve_target_sides


class GripperCloseArms(Node):
    """一键闭合夹爪"""

    def __init__(self):
        super().__init__("gripper_close_arms")
        self.declare_parameter("gripper_ns", "/gripper")
        self.declare_parameter("side", "both")
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("wait", False)
        self.declare_parameter("command_repeats", 1)
        self.declare_parameter("command_interval", 0.1)
        self.declare_parameter("timeout", 10.0)
        self.declare_parameter("position_tolerance", 0.1)


def main(args=None):
    rclpy.init(args=args)
    node = GripperCloseArms()

    gripper_ns = str(node.get_parameter("gripper_ns").value)
    target_sides = resolve_target_sides(str(node.get_parameter("side").value))
    speed = float(node.get_parameter("speed").value)
    wait = bool(node.get_parameter("wait").value)
    command_repeats = max(1, int(node.get_parameter("command_repeats").value))
    command_interval = max(0.0, float(node.get_parameter("command_interval").value))
    timeout = float(node.get_parameter("timeout").value)
    tolerance = float(node.get_parameter("position_tolerance").value)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    ok = True
    try:
        controller = GripperController(node, gripper_ns, wait_timeout=3.0)

        node.get_logger().info(
            f"闭合夹爪 sides={list(target_sides)} (speed={speed}, repeats={command_repeats})"
        )
        for index in range(command_repeats):
            for s in target_sides:
                controller.close(s, speed=speed)
            controller.flush(target_sides, timeout=1.0)
            if index + 1 < command_repeats:
                time.sleep(command_interval)

        # 短暂驻留，确保 DDS 报文完全发出再销毁节点
        time.sleep(0.08)

        if wait:
            node.get_logger().info(
                f"等待闭合到位 (position >= {1.0 - tolerance:.2f})..."
            )
            results = {
                s: controller.wait_position(s, 1.0, timeout=timeout, tolerance=tolerance)
                for s in target_sides
            }
            if all(results.values()):
                node.get_logger().info(f"夹爪已闭合: {list(target_sides)}")
            else:
                ok = False
                detail = ", ".join(
                    f"{s}: ok={results[s]} pos={controller.read_position(s):.3f} status={controller.read_status(s)}"
                    for s in target_sides
                )
                node.get_logger().warn(f"闭合等待超时: {detail}")
        else:
            node.get_logger().info("闭合命令已发送并确认送达")
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
