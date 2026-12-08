#!/usr/bin/env python3
"""
xtrainer_gripper: 双臂夹爪 ROS2 驱动节点 (单节点管理左右两个夹爪)

特性:
  - 支持启动时按舵机 ID (左=21, 右=22) 自动核验并重绑串口，避免 /dev/ttyUSB0/1 调换导致失控
  - 单侧串口离线/拔出时平滑降级为 OFFLINE 状态，不崩溃、不阻塞在线侧
  - 使用 MultiThreadedExecutor + 回调组隔离，避免串口状态轮询阻塞控制命令回调
  - 默认参数可自动从统一配置文件 hardware_config.yaml 加载

话题 (使用节点命名空间隔离，如 /gripper/left/command):
  ~/left/command   (std_msgs/Float32MultiArray)  — [position, speed]
  ~/left/state     (std_msgs/Float32MultiArray)  — [position, load]
  ~/left/status    (std_msgs/String)             — "OPENED" / "CLOSED" / "MOVING" / "ERROR" / "OFFLINE"
  ~/left/position  (std_msgs/Int32)              — 原始位置读数
  ~/left/torque    (std_msgs/Int32)              — 运行时设定力矩限制 (0~1000)
  ~/left/load_raw  (std_msgs/Int32)              — 原始负载读数 (0~1000)
  ~/right/xxx      ... (同上)
"""

import os
import queue
import threading
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32, String

from .scservo_sdk import (
    SMS_STS_PRESENT_LOAD_L,
    PortHandler,
    protocol_packet_handler,
    sms_sts,
)


def _try_set_latency_timer(port_path: str) -> None:
    """尝试将 FTDI USB-485 的 latency_timer 设为 1ms，无权限时静默跳过。"""
    if not port_path:
        return
    try:
        tty_name = os.path.basename(os.path.realpath(port_path))
        sysfs_path = Path(f"/sys/bus/usb-serial/devices/{tty_name}/latency_timer")
        if sysfs_path.is_file():
            sysfs_path.write_text("1", encoding="utf-8")
    except OSError:
        pass


def _default_ping_port(port: str, servo_id: int, baudrate: int) -> bool:
    """在指定串口上以指定波特率 Ping 单个舵机 ID。"""
    if not port or not os.path.exists(port):
        return False
    _try_set_latency_timer(port)
    ph = PortHandler(port)
    try:
        if not ph.setBaudRate(baudrate):
            return False
        servo = sms_sts(ph)
        _, result, error = servo.ping(servo_id)
        return result == 0 and error == 0
    except Exception:
        return False
    finally:
        try:
            if ph.is_open:
                ph.closePort()
        except Exception:
            pass


def _list_candidate_ports() -> List[str]:
    """枚举当前系统上所有候选 USB 串口。"""
    ports: List[str] = []
    try:
        import serial.tools.list_ports as list_ports

        for info in sorted(list_ports.comports(), key=lambda p: p.device):
            dev = info.device
            if dev.startswith("/dev/ttyUSB") or dev.startswith("/dev/ttyACM") or info.vid is not None:
                ports.append(dev)
    except Exception:
        pass
    return ports


def resolve_gripper_ports(
    left_cfg: Dict[str, Any],
    right_cfg: Dict[str, Any],
    baudrate: int = 1000000,
    auto_detect: bool = True,
    logger=None,
    ping_fn: Optional[Callable[[str, int, int], bool]] = None,
    candidate_ports: Optional[List[str]] = None,
) -> Dict[str, Tuple[Optional[str], bool]]:
    """按舵机 ID 核验并自动解析左右夹爪的物理串口。

    Args:
        left_cfg:  {"enabled": bool, "servo_id": int, "port": str, "serial_by_id": str}
        right_cfg: 同上
        baudrate:  串口波特率 (默认 1000000)
        auto_detect: 为 True 且预设串口 Ping 失败或为 "auto" 时，自动扫描串口按 ID 匹配
        logger:    可选 ROS2 logger
        ping_fn:   可注入的探测函数 ping_fn(port, servo_id, baudrate) -> bool (便于离线单测)
        candidate_ports: 可注入候选串口列表 (便于离线单测)

    Returns:
        {"left": (resolved_port, online), "right": (resolved_port, online)}
    """
    probe = ping_fn or _default_ping_port
    side_cfgs = {"left": left_cfg, "right": right_cfg}
    resolved: Dict[str, Tuple[Optional[str], bool]] = {}
    claimed_realpaths = set()
    unresolved_sides: List[str] = []

    def _log_info(msg: str) -> None:
        if logger is not None:
            logger.info(msg)

    def _log_warn(msg: str) -> None:
        if logger is not None:
            logger.warn(msg)

    def _canonical(p: str) -> str:
        return os.path.realpath(p) if os.path.exists(p) else p

    # 第 1 阶段: 检查各侧配置的首选串口 (优先 serial_by_id, 其次 port)
    for side in ("left", "right"):
        sc = side_cfgs[side]
        if not bool(sc.get("enabled", True)):
            resolved[side] = (None, False)
            _log_info(f"[{side}] 配置为禁用 (enabled=false)，跳过初始化")
            continue

        servo_id = int(sc["servo_id"])
        preferred_list: List[str] = []
        by_id = str(sc.get("serial_by_id", "") or "").strip()
        port = str(sc.get("port", "") or "").strip()
        if by_id:
            preferred_list.append(by_id)
        if port and port.lower() != "auto" and port not in preferred_list:
            preferred_list.append(port)

        matched_port: Optional[str] = None
        for cand in preferred_list:
            canon = _canonical(cand)
            if canon in claimed_realpaths:
                continue
            if probe(cand, servo_id, baudrate):
                matched_port = cand
                claimed_realpaths.add(canon)
                break

        if matched_port is not None:
            resolved[side] = (matched_port, True)
            _log_info(f"[{side}] 预设串口匹配成功: port={matched_port}, ID={servo_id}")
        else:
            unresolved_sides.append(side)

    # 第 2 阶段: 对未匹配的侧，若开启 auto_detect，则扫描所有候选 USB 串口按 ID 匹配
    if unresolved_sides and auto_detect:
        scan_ports: List[str] = []
        raw_candidates = (
            list(candidate_ports)
            if candidate_ports is not None
            else _list_candidate_ports()
        )
        # 也把对侧的配置 port 纳入候选池（应对左右串口互换且 list_ports 未列出时）
        for sc in side_cfgs.values():
            p = str(sc.get("port", "") or "").strip()
            if p and p.lower() != "auto" and p not in raw_candidates:
                raw_candidates.append(p)
            b = str(sc.get("serial_by_id", "") or "").strip()
            if b and b not in raw_candidates:
                raw_candidates.append(b)

        seen_canon = set(claimed_realpaths)
        for p in raw_candidates:
            c = _canonical(p)
            if c not in seen_canon:
                seen_canon.add(c)
                scan_ports.append(p)

        for side in list(unresolved_sides):
            servo_id = int(side_cfgs[side]["servo_id"])
            matched_port = None
            for cand in scan_ports:
                c = _canonical(cand)
                if c in claimed_realpaths:
                    continue
                if probe(cand, servo_id, baudrate):
                    matched_port = cand
                    claimed_realpaths.add(c)
                    break

            if matched_port is not None:
                orig_port = side_cfgs[side].get("port", "")
                _log_warn(
                    f"[{side}] 检测到串口变更，已按舵机 ID={servo_id} 自动重绑: "
                    f"{orig_port} -> {matched_port}"
                )
                resolved[side] = (matched_port, True)
                unresolved_sides.remove(side)

    # 第 3 阶段: 仍未找到的侧标记为离线（保留端口信息供日志提示，不崩溃节点）
    for side in unresolved_sides:
        sc = side_cfgs[side]
        _log_warn(
            f"[{side}] 未在任何串口找到舵机 ID={sc['servo_id']} (预设 port={sc.get('port')})，"
            "该侧夹爪进入 OFFLINE 模式，不影响另一侧工作"
        )
        resolved[side] = (None, False)

    return resolved


def _load_hw_gripper_defaults() -> Dict[str, Any]:
    """尝试从统一硬件配置文件加载夹爪默认参数，不可用时退回内置默认值。"""
    defaults: Dict[str, Any] = {
        "baudrate": 1000000,
        "publish_rate": 20.0,
        "torque_limit": 300,
        "auto_detect_by_id": True,
        "left": {
            "enabled": True,
            "servo_id": 21,
            "port": "/dev/ttyUSB0",
            "serial_by_id": "",
            "min_pos": 1981,
            "max_pos": 3069,
        },
        "right": {
            "enabled": True,
            "servo_id": 22,
            "port": "/dev/ttyUSB1",
            "serial_by_id": "",
            "min_pos": 1981,
            "max_pos": 3069,
        },
    }
    try:
        from xtrainer_control.hardware_config import load_hardware_config

        cfg = load_hardware_config()
        gcfg = cfg.get("grippers")
        if isinstance(gcfg, dict):
            defaults["baudrate"] = int(gcfg.get("baudrate", defaults["baudrate"]))
            defaults["publish_rate"] = float(gcfg.get("publish_rate", defaults["publish_rate"]))
            defaults["torque_limit"] = int(gcfg.get("torque_limit", defaults["torque_limit"]))
            defaults["auto_detect_by_id"] = bool(
                gcfg.get("auto_detect_by_id", defaults["auto_detect_by_id"])
            )
            for side in ("left", "right"):
                if isinstance(gcfg.get(side), dict):
                    defaults[side].update(gcfg[side])
    except Exception:
        pass
    return defaults


class _GripperDriver:
    """单个夹爪的硬件驱动 + 话题"""

    def __init__(
        self,
        node: Node,
        side: str,
        port: Optional[str],
        servo_id: int,
        servo_min: int,
        servo_max: int,
        pub_rate: float,
        torque_limit: int,
        baudrate: int = 1000000,
        online: bool = True,
    ):
        self._node = node
        self._side = side  # "left" or "right"
        self._port = port
        self._servo_id = servo_id
        self._servo_min = servo_min
        self._servo_max = servo_max
        self._torque_limit = torque_limit
        self._online = False
        self._port_handler = None
        self._pack_handler = None
        self._servo = None

        self._cmd_lock = threading.Lock()
        self._cmd_queue: "queue.Queue[Tuple[float, float]]" = queue.Queue()

        # 独立回调组: 订阅接收与串口轮询隔离，配合 MultiThreadedExecutor 避免阻塞
        self._sub_cb_group = MutuallyExclusiveCallbackGroup()
        self._timer_cb_group = MutuallyExclusiveCallbackGroup()

        if online and port:
            self._init_hardware(port, baudrate, servo_id, torque_limit)
        else:
            self._node.get_logger().warn(
                f"[{side}] 处于 OFFLINE 状态 (port={port}, id={servo_id})"
            )

        # ── 话题 ──
        self._cmd_sub = node.create_subscription(
            Float32MultiArray,
            f"{side}/command",
            self._cmd_callback,
            10,
            callback_group=self._sub_cb_group,
        )
        self._torque_sub = node.create_subscription(
            Int32,
            f"{side}/torque",
            self._torque_callback,
            10,
            callback_group=self._sub_cb_group,
        )
        self._state_pub = node.create_publisher(Float32MultiArray, f"{side}/state", 10)
        self._status_pub = node.create_publisher(String, f"{side}/status", 10)
        self._raw_pos_pub = node.create_publisher(Int32, f"{side}/position", 10)
        self._raw_load_pub = node.create_publisher(Int32, f"{side}/load_raw", 10)

        # ── 定时器 ──
        self._state_timer = node.create_timer(
            1.0 / max(1.0, float(pub_rate)),
            self._publish_state,
            callback_group=self._timer_cb_group,
        )
        self._cmd_timer = node.create_timer(
            0.03,
            self._process_command,
            callback_group=self._timer_cb_group,
        )

    def _init_hardware(
        self, port: str, baudrate: int, servo_id: int, torque_limit: int
    ) -> None:
        self._node.get_logger().info(
            f"[{self._side}] 初始化 port={port}, id={servo_id}, "
            f"range=[{self._servo_min}, {self._servo_max}]"
        )
        _try_set_latency_timer(port)
        try:
            self._port_handler = PortHandler(port)
            self._pack_handler = protocol_packet_handler(self._port_handler, 0)
            self._servo = sms_sts(self._port_handler)
            if not self._port_handler.setBaudRate(baudrate):
                raise RuntimeError(f"setBaudRate({baudrate}) failed for {port}")
        except Exception as exc:
            self._node.get_logger().error(
                f"[{self._side}] 打开串口 {port} 失败: {exc}，降级为 OFFLINE 模式"
            )
            self._online = False
            return

        model_number, result, error = self._servo.ping(servo_id)
        if error == 0 and result == 0:
            self._node.get_logger().info(
                f"[{self._side}] Ping OK: ID={servo_id}, model={model_number}"
            )
            self._online = True
        else:
            self._node.get_logger().error(
                f"[{self._side}] Ping 失败: result={result}, error={error}. "
                f"请检查串口 {port} 和舵机 ID {servo_id}"
            )
            self._online = False
            return

        ft_comm_result, ft_error = self._pack_handler.write1ByteTxRx(servo_id, 40, 1)
        if ft_comm_result != 0 or ft_error != 0:
            self._node.get_logger().warn(
                f"[{self._side}] Torque Enable 失败: comm_result={ft_comm_result}, error={ft_error}"
            )

        self._set_torque_hw(torque_limit)
        self._node.get_logger().info(f"[{self._side}] 力矩限制已设置: {torque_limit}")

    def close(self) -> None:
        if self._port_handler is not None and getattr(self._port_handler, "is_open", False):
            try:
                self._port_handler.closePort()
            except Exception:
                pass

    # ═══════════════════════════════════════════════════════════════
    #  命令
    # ═══════════════════════════════════════════════════════════════

    def _cmd_callback(self, msg: Float32MultiArray):
        data = list(msg.data)
        if len(data) < 1:
            return
        position = max(0.0, min(1.0, float(data[0])))
        speed = max(0.0, min(1.0, float(data[1]))) if len(data) >= 2 else 1.0
        self._cmd_queue.put((position, speed))
        self._node.get_logger().info(
            f"[{self._side}] 接收到命令: position={position:.3f}, speed={speed:.3f}"
        )

    def _torque_callback(self, msg: Int32):
        val = max(0, min(1000, msg.data))
        self._torque_limit = val
        if not self._online:
            self._node.get_logger().warn(
                f"[{self._side}] 夹爪 OFFLINE，忽略力矩设置: {val}",
                throttle_duration_sec=5.0,
            )
            return
        self._set_torque_hw(val)
        self._node.get_logger().info(f"[{self._side}] 力矩限制已更新: {val}")

    def _process_command(self):
        try:
            position, speed = self._cmd_queue.get_nowait()
        except queue.Empty:
            return
        if not self._online:
            self._node.get_logger().warn(
                f"[{self._side}] 夹爪 OFFLINE，无法执行命令 position={position:.3f}",
                throttle_duration_sec=5.0,
            )
            return
        self._move(position, speed)
        self._node.get_logger().info(
            f"[{self._side}] 执行命令: position={position:.3f}, speed={speed:.3f}"
        )

    # ═══════════════════════════════════════════════════════════════
    #  舵机通信
    # ═══════════════════════════════════════════════════════════════

    def _set_torque_hw(self, limit: int):
        if not self._online or self._pack_handler is None:
            return
        with self._cmd_lock:
            result, error = self._pack_handler.write2ByteTxRx(self._servo_id, 48, limit)
        if result != 0 or error != 0:
            self._node.get_logger().error(
                f"[{self._side}] 力矩限制设置失败: result={result}, error={error}"
            )

    def _normalized_to_servo(self, val: float) -> int:
        # 0.0=张开→_servo_max, 1.0=闭合→_servo_min
        return int(self._servo_max - val * (self._servo_max - self._servo_min))

    def _servo_to_normalized(self, raw: int) -> float:
        # _servo_max=张开→0.0, _servo_min=闭合→1.0
        return (self._servo_max - raw) / (self._servo_max - self._servo_min)

    def _move(self, position: float, speed: float):
        if not self._online or self._servo is None:
            return
        target_pos = self._normalized_to_servo(position)
        target_speed = int(speed * 4095)
        with self._cmd_lock:
            result, error = self._servo.WritePosEx(
                self._servo_id, target_pos, target_speed, 0
            )
        if result != 0 or error != 0:
            self._node.get_logger().error(
                f"[{self._side}] WritePosEx failed: result={result}, error={error}"
            )

    def _read_raw_position(self) -> int:
        if not self._online or self._servo is None:
            return -1
        with self._cmd_lock:
            raw, result, error = self._servo.ReadPos(self._servo_id)
        if result != 0 or error != 0:
            self._node.get_logger().debug(
                f"[{self._side}] ReadPos failed: result={result}, error={error}",
                throttle_duration_sec=5.0,
            )
            return -1
        return raw

    def _read_raw_load(self) -> int:
        if not self._online or self._pack_handler is None:
            return -1
        with self._cmd_lock:
            raw, result, error = self._pack_handler.read2ByteTxRx(
                self._servo_id, SMS_STS_PRESENT_LOAD_L
            )
        if result != 0 or error != 0:
            self._node.get_logger().debug(
                f"[{self._side}] ReadLoad failed: result={result}, error={error}",
                throttle_duration_sec=5.0,
            )
            return -1
        return raw

    def _publish_state(self):
        if not self._online:
            state_msg = Float32MultiArray()
            state_msg.data = [-1.0, -1.0]
            self._state_pub.publish(state_msg)
            self._raw_pos_pub.publish(Int32(data=-1))
            self._raw_load_pub.publish(Int32(data=-1))
            self._status_pub.publish(String(data="OFFLINE"))
            return

        raw_pos = self._read_raw_position()
        raw_load = self._read_raw_load()

        pos = -1.0 if raw_pos < 0 else self._servo_to_normalized(raw_pos)
        load = -1.0 if raw_load < 0 else raw_load / 1000.0

        state_msg = Float32MultiArray()
        state_msg.data = [float(pos), float(load)]
        self._state_pub.publish(state_msg)
        self._raw_pos_pub.publish(Int32(data=raw_pos))
        self._raw_load_pub.publish(Int32(data=raw_load))

        if pos < 0.0:
            status = "ERROR"
        elif pos < 0.05:
            status = "OPENED"
        elif pos > 0.95:
            status = "CLOSED"
        else:
            status = "MOVING"
        self._status_pub.publish(String(data=status))


class GripperNode(Node):
    """双臂夹爪 ROS2 驱动节点 (管理左右两个夹爪)"""

    def __init__(self):
        super().__init__("gripper_node")

        defaults = _load_hw_gripper_defaults()

        # 通用参数
        self.declare_parameter("publish_rate", float(defaults["publish_rate"]))
        self.declare_parameter("torque_limit", int(defaults["torque_limit"]))
        self.declare_parameter("baudrate", int(defaults["baudrate"]))
        self.declare_parameter("auto_detect_by_id", bool(defaults["auto_detect_by_id"]))

        # 每侧参数
        for side in ("left", "right"):
            sc = defaults[side]
            self.declare_parameter(f"{side}_enabled", bool(sc.get("enabled", True)))
            self.declare_parameter(f"{side}_port", str(sc.get("port", "")))
            self.declare_parameter(f"{side}_serial_by_id", str(sc.get("serial_by_id", "")))
            self.declare_parameter(f"{side}_servo_id", int(sc.get("servo_id", 21 if side == "left" else 22)))
            self.declare_parameter(f"{side}_servo_min_pos", int(sc.get("min_pos", 1981)))
            self.declare_parameter(f"{side}_servo_max_pos", int(sc.get("max_pos", 3069)))

        pub_rate = float(self.get_parameter("publish_rate").value)
        torque_limit = int(self.get_parameter("torque_limit").value)
        baudrate = int(self.get_parameter("baudrate").value)
        auto_detect = bool(self.get_parameter("auto_detect_by_id").value)

        left_cfg = {
            "enabled": bool(self.get_parameter("left_enabled").value),
            "port": str(self.get_parameter("left_port").value),
            "serial_by_id": str(self.get_parameter("left_serial_by_id").value),
            "servo_id": int(self.get_parameter("left_servo_id").value),
        }
        right_cfg = {
            "enabled": bool(self.get_parameter("right_enabled").value),
            "port": str(self.get_parameter("right_port").value),
            "serial_by_id": str(self.get_parameter("right_serial_by_id").value),
            "servo_id": int(self.get_parameter("right_servo_id").value),
        }

        resolved = resolve_gripper_ports(
            left_cfg,
            right_cfg,
            baudrate=baudrate,
            auto_detect=auto_detect,
            logger=self.get_logger(),
        )

        left_port, left_online = resolved["left"]
        right_port, right_online = resolved["right"]

        self._left = _GripperDriver(
            self,
            "left",
            port=left_port,
            servo_id=left_cfg["servo_id"],
            servo_min=int(self.get_parameter("left_servo_min_pos").value),
            servo_max=int(self.get_parameter("left_servo_max_pos").value),
            pub_rate=pub_rate,
            torque_limit=torque_limit,
            baudrate=baudrate,
            online=left_online,
        )
        self._right = _GripperDriver(
            self,
            "right",
            port=right_port,
            servo_id=right_cfg["servo_id"],
            servo_min=int(self.get_parameter("right_servo_min_pos").value),
            servo_max=int(self.get_parameter("right_servo_max_pos").value),
            pub_rate=pub_rate,
            torque_limit=torque_limit,
            baudrate=baudrate,
            online=right_online,
        )

        self.get_logger().info(
            f"双臂夹爪节点初始化完成 (left_online={left_online}, right_online={right_online})"
        )

    def close_ports(self) -> None:
        self._left.close()
        self._right.close()


def main(args=None):
    rclpy.init(args=args)
    node = GripperNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.close_ports()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
