"""xtrainer_gripper 离线单元测试: 串口按舵机 ID 动态匹配 + 短生命周期指令可靠送达。"""

import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from xtrainer_gripper.gripper_control import GripperController, _has_active_executor
from xtrainer_gripper.gripper_node import resolve_gripper_ports


def test_resolve_gripper_ports_swapped_ports():
    """模拟 /dev/ttyUSB0 接右夹爪(ID=22)、/dev/ttyUSB1 接左夹爪(ID=21) 调换场景。"""
    hardware_map = {
        "/dev/ttyUSB0": 22,
        "/dev/ttyUSB1": 21,
    }

    def fake_ping(port, servo_id, _baudrate):
        return hardware_map.get(port) == servo_id

    resolved = resolve_gripper_ports(
        left_cfg={"enabled": True, "servo_id": 21, "port": "/dev/ttyUSB0", "serial_by_id": ""},
        right_cfg={"enabled": True, "servo_id": 22, "port": "/dev/ttyUSB1", "serial_by_id": ""},
        auto_detect=True,
        ping_fn=fake_ping,
        candidate_ports=["/dev/ttyUSB0", "/dev/ttyUSB1"],
    )

    assert resolved["left"] == ("/dev/ttyUSB1", True)
    assert resolved["right"] == ("/dev/ttyUSB0", True)


def test_resolve_gripper_ports_single_side_offline():
    """仅左夹爪在线、右夹爪拔出时，左正常在线、右平滑降级离线不抛异常。"""
    hardware_map = {"/dev/ttyUSB1": 21}

    def fake_ping(port, servo_id, _baudrate):
        return hardware_map.get(port) == servo_id

    resolved = resolve_gripper_ports(
        left_cfg={"enabled": True, "servo_id": 21, "port": "/dev/ttyUSB0", "serial_by_id": ""},
        right_cfg={"enabled": True, "servo_id": 22, "port": "/dev/ttyUSB1", "serial_by_id": ""},
        auto_detect=True,
        ping_fn=fake_ping,
        candidate_ports=["/dev/ttyUSB1"],
    )

    assert resolved["left"] == ("/dev/ttyUSB1", True)
    assert resolved["right"] == (None, False)


def test_gripper_short_lived_commands_reliable_delivery():
    """模拟短生命周期 open/close 命令连续发送 10 次，确认 100% 送达订阅方。"""
    rclpy.init()
    received = {"left": [], "right": []}
    lock = threading.Lock()

    sub_node = Node("mock_gripper_driver_sub")
    for side in ("left", "right"):
        sub_node.create_subscription(
            Float32MultiArray,
            f"/test_gripper/{side}/command",
            lambda msg, s=side: _record(lock, received, s, list(msg.data)),
            10,
        )

    sub_ex = SingleThreadedExecutor()
    sub_ex.add_node(sub_node)
    sub_thread = threading.Thread(target=sub_ex.spin, daemon=True)
    sub_thread.start()

    try:
        for i in range(10):
            pub_node = Node(f"test_gripper_cli_{i}")
            # 验证即便先调一次 rclpy.spin_once 也不会误判为已有活跃 executor
            rclpy.spin_once(pub_node, timeout_sec=0.01)
            assert _has_active_executor(pub_node) is False

            pub_ex = SingleThreadedExecutor()
            pub_ex.add_node(pub_node)
            pub_thread = threading.Thread(target=pub_ex.spin, daemon=True)
            pub_thread.start()
            try:
                assert _has_active_executor(pub_node) is True
                ctrl = GripperController(pub_node, gripper_ns="/test_gripper", wait_timeout=3.0)
                if i % 2 == 0:
                    ctrl.open_both(speed=1.0)
                else:
                    ctrl.close_both(speed=0.8)
                ctrl.flush(("left", "right"), timeout=1.0)
                time.sleep(0.03)
            finally:
                pub_ex.shutdown()
                pub_thread.join(timeout=2.0)
                pub_node.destroy_node()

        # 等待订阅端消费完队列
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            with lock:
                if len(received["left"]) == 10 and len(received["right"]) == 10:
                    break
            time.sleep(0.02)

        with lock:
            assert len(received["left"]) == 10
            assert len(received["right"]) == 10
    finally:
        sub_ex.shutdown()
        sub_thread.join(timeout=2.0)
        sub_node.destroy_node()
        rclpy.try_shutdown()


def _record(lock, store, side, data):
    with lock:
        store[side].append(data)
