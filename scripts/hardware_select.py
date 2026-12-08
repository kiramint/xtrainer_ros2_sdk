#!/usr/bin/env python3
"""XTrainer 交互式硬件识别与配置向导。

功能:
  1. 自动扫描 USB 串口，通过 Feetech 舵机 ID (默认左=21, 右=22) 识别左右夹爪，
     记录当前串口及持久化 /dev/serial/by-id 路径并写入统一配置文件。
  2. 依次打开当前在线的 RealSense 摄像头彩色预览画面，支持按键选择角色:
     [1] top / [2] top_435 / [3] left / [4] right / [5] 自定义名称 / [0/s/ESC] 跳过。
     仅启用在线且已分配角色的相机，不在线或未选中的相机将标记 enabled=false 不再启动。

用法:
  python3 scripts/hardware_select.py
  python3 scripts/hardware_select.py --dry-run
  python3 scripts/hardware_select.py --no-gui
  python3 scripts/hardware_select.py --skip-grippers
  python3 scripts/hardware_select.py --skip-cameras
"""

from __future__ import annotations

import argparse
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

# 确保无需预先 source install/setup.bash 也能直接导入仓库内包
_REPO_ROOT = Path(os.path.realpath(__file__)).resolve().parents[1]
for _pkg_root in (_REPO_ROOT / "xtrainer_control", _REPO_ROOT / "xtrainer_gripper"):
    _pkg_str = str(_pkg_root)
    if _pkg_root.is_dir() and _pkg_str not in sys.path:
        sys.path.insert(0, _pkg_str)

from xtrainer_control.hardware_config import (  # noqa: E402
    get_online_realsense_devices,
    load_hardware_config,
    make_default_camera_config,
    resolve_hardware_config_path,
    save_hardware_config,
)

_PRESET_ROLES: Dict[str, str] = {
    "1": "top",
    "2": "top_435",
    "3": "left",
    "4": "right",
}


# ═══════════════════════════════════════════════════════════════════════
#  1. 夹爪串口扫描与按舵机 ID 自动识别
# ═══════════════════════════════════════════════════════════════════════


def _try_set_latency_timer(port_path: str) -> None:
    real = os.path.realpath(port_path)
    tty_name = os.path.basename(real)
    sysfs_path = Path(f"/sys/bus/usb-serial/devices/{tty_name}/latency_timer")
    if sysfs_path.is_file():
        try:
            sysfs_path.write_text("1", encoding="utf-8")
        except OSError:
            pass


def _build_by_id_map() -> Dict[str, str]:
    """返回 {realpath('/dev/ttyUSBx'): '/dev/serial/by-id/...'}，仅保留唯一映射。"""
    by_id_dir = Path("/dev/serial/by-id")
    if not by_id_dir.is_dir():
        return {}
    real_to_links: Dict[str, List[str]] = {}
    link_counts: Dict[str, int] = {}
    for entry in sorted(by_id_dir.iterdir()):
        if not entry.is_symlink():
            continue
        target = os.path.realpath(str(entry))
        real_to_links.setdefault(target, []).append(str(entry))
        link_counts[entry.name] = link_counts.get(entry.name, 0) + 1

    # 检查是否存在多个 tty 共享同一前缀（部分克隆 FTDI 芯片序列号相同）
    unique_map: Dict[str, str] = {}
    for target, links in real_to_links.items():
        if len(links) == 1:
            unique_map[target] = links[0]
    return unique_map


def _enumerate_candidate_serial_ports() -> List[Dict[str, str]]:
    """列出所有候选 USB 串口设备。"""
    try:
        import serial.tools.list_ports as list_ports
    except ImportError:
        print("[WARN] 未安装 pyserial，无法扫描夹爪串口。")
        return []

    by_id_map = _build_by_id_map()
    candidates: List[Dict[str, str]] = []
    for info in sorted(list_ports.comports(), key=lambda p: p.device):
        dev = info.device
        is_usb = (
            dev.startswith("/dev/ttyUSB")
            or dev.startswith("/dev/ttyACM")
            or info.vid is not None
        )
        if not is_usb:
            continue
        real = os.path.realpath(dev)
        candidates.append({
            "port": dev,
            "serial_by_id": by_id_map.get(real, ""),
            "description": info.description or "",
            "hwid": info.hwid or "",
        })
    return candidates


def _probe_port_servos(
    port: str,
    baudrate: int,
    priority_ids: List[int],
    full_scan: bool = False,
) -> List[Tuple[int, int]]:
    """探测单个串口上在线的 Feetech 舵机，返回 [(servo_id, model_number), ...]。"""
    from xtrainer_gripper.scservo_sdk import PortHandler, sms_sts

    _try_set_latency_timer(port)
    ph = PortHandler(port)
    try:
        if not ph.setBaudRate(baudrate):
            return []
    except Exception:
        return []

    servo = sms_sts(ph)
    found: List[Tuple[int, int]] = []
    seen = set()
    try:
        for sid in priority_ids:
            if sid in seen or sid == 0xFE:
                continue
            model, result, error = servo.ping(sid)
            if result == 0 and error == 0:
                found.append((sid, int(model)))
                seen.add(sid)

        if full_scan and not found:
            for sid in range(0, 254):
                if sid in seen or sid == 0xFE:
                    continue
                model, result, error = servo.ping(sid)
                if result == 0 and error == 0:
                    found.append((sid, int(model)))
                    seen.add(sid)
    finally:
        try:
            ph.closePort()
        except Exception:
            pass
    return found


def configure_grippers(
    cfg: Dict[str, Any],
    interactive: bool = True,
) -> None:
    """自动通过舵机 ID 扫描并配置左右夹爪串口。"""
    print("\n" + "=" * 64)
    print("步骤 1/2: 扫描 USB 串口并按舵机 ID 自动识别左右夹爪")
    print("=" * 64)

    gcfg = cfg.setdefault("grippers", {})
    baudrate = int(gcfg.get("baudrate", 1000000))
    left_cfg = gcfg.setdefault("left", {})
    right_cfg = gcfg.setdefault("right", {})
    left_id = int(left_cfg.get("servo_id", 21))
    right_id = int(right_cfg.get("servo_id", 22))
    gcfg["auto_detect_by_id"] = True

    ports = _enumerate_candidate_serial_ports()
    if not ports:
        print("  [WARN] 未检测到任何 USB 串口 (/dev/ttyUSB* / /dev/ttyACM*)。")
        left_cfg["enabled"] = False
        right_cfg["enabled"] = False
        return

    print(f"  检测到 {len(ports)} 个 USB 串口，优先探测舵机 ID: left={left_id}, right={right_id}")

    detected: Dict[int, Dict[str, Any]] = {}
    unmatched_ports: List[Dict[str, str]] = []

    for pinfo in ports:
        port = pinfo["port"]
        servos = _probe_port_servos(port, baudrate, [left_id, right_id], full_scan=False)
        if servos:
            for sid, model in servos:
                detected[sid] = {**pinfo, "servo_id": sid, "model": model}
                print(
                    f"  [OK] {port} -> 舵机 ID={sid} (model={model})"
                    + (f" | by-id: {pinfo['serial_by_id']}" if pinfo["serial_by_id"] else "")
                )
        else:
            unmatched_ports.append(pinfo)

    # 若预设左右 ID 未全部找到，对剩余串口进行 0~253 全扫描
    if (left_id not in detected or right_id not in detected) and unmatched_ports:
        print("  预设 ID 未全部匹配，对剩余串口执行全 ID 扫描 (0~253)...")
        for pinfo in unmatched_ports:
            port = pinfo["port"]
            servos = _probe_port_servos(port, baudrate, [], full_scan=True)
            for sid, model in servos:
                detected[sid] = {**pinfo, "servo_id": sid, "model": model}
                print(f"  [OK] {port} -> 发现舵机 ID={sid} (model={model})")

    assigned_ids = set()

    if left_id in detected:
        info = detected[left_id]
        left_cfg["enabled"] = True
        left_cfg["servo_id"] = left_id
        left_cfg["port"] = info["port"]
        left_cfg["serial_by_id"] = info["serial_by_id"]
        assigned_ids.add(left_id)
    else:
        left_cfg["enabled"] = False

    if right_id in detected:
        info = detected[right_id]
        right_cfg["enabled"] = True
        right_cfg["servo_id"] = right_id
        right_cfg["port"] = info["port"]
        right_cfg["serial_by_id"] = info["serial_by_id"]
        assigned_ids.add(right_id)
    else:
        right_cfg["enabled"] = False

    # 若发现非预设 ID 的未知舵机，且允许交互，提供人工指派机会
    extra_servos = [info for sid, info in detected.items() if sid not in assigned_ids]
    if extra_servos and interactive:
        for info in extra_servos:
            print(
                f"\n  发现非默认 ID 舵机: port={info['port']}, ID={info['servo_id']}, model={info['model']}"
            )
            ans = input("  是否指定为夹爪? [l=左 / r=右 / 回车跳过]: ").strip().lower()
            if ans in ("l", "left"):
                left_cfg["enabled"] = True
                left_cfg["servo_id"] = int(info["servo_id"])
                left_cfg["port"] = info["port"]
                left_cfg["serial_by_id"] = info["serial_by_id"]
            elif ans in ("r", "right"):
                right_cfg["enabled"] = True
                right_cfg["servo_id"] = int(info["servo_id"])
                right_cfg["port"] = info["port"]
                right_cfg["serial_by_id"] = info["serial_by_id"]

    if not left_cfg.get("enabled"):
        print(f"  [WARN] 未检测到左夹爪 (期望 ID={left_id})，已标记 left.enabled=false")
    if not right_cfg.get("enabled"):
        print(f"  [WARN] 未检测到右夹爪 (期望 ID={right_id})，已标记 right.enabled=false")


# ═══════════════════════════════════════════════════════════════════════
#  2. RealSense 在线相机预览与交互选角
# ═══════════════════════════════════════════════════════════════════════


def _draw_overlay(
    frame,
    idx: int,
    total: int,
    dev: Dict[str, str],
    assigned: Dict[str, str],
):
    import cv2

    img = frame.copy()
    h, w = img.shape[:2]
    banner_h = min(115, max(85, h // 5))
    overlay = img.copy()
    cv2.rectangle(overlay, (0, 0), (w, banner_h), (20, 20, 20), -1)
    cv2.addWeighted(overlay, 0.72, img, 0.28, 0, img)

    usb = dev.get("usb_type") or "?"
    line1 = f"Camera [{idx}/{total}]  Model: {dev.get('name', 'RealSense')}  |  SN: {dev['serial_no']}  |  USB: {usb}"
    assigned_text = ", ".join(f"{r}={sn}" for r, sn in assigned.items()) if assigned else "none"
    line2 = f"Assigned: {assigned_text}"
    line3 = "[1] top   [2] top_435   [3] left   [4] right   [5] custom (terminal)   [0/s/ESC] skip"

    cv2.putText(img, line1, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(img, line2, (12, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (180, 230, 255), 1, cv2.LINE_AA)
    cv2.putText(img, line3, (12, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (100, 255, 140), 1, cv2.LINE_AA)
    return img


def _prompt_custom_role() -> Optional[str]:
    while True:
        raw = input("  请输入自定义相机角色名 (仅限字母/数字/下划线，如 front，直接回车跳过): ").strip()
        if not raw:
            return None
        if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", raw):
            return raw
        print("  名称无效，请以字母开头且仅包含字母、数字和下划线。")


def _prompt_role_terminal(
    idx: int, total: int, dev: Dict[str, str], assigned: Dict[str, str]
) -> Optional[str]:
    print(
        f"\n  相机 [{idx}/{total}] Model={dev.get('name', 'RealSense')} | "
        f"SN={dev['serial_no']} | USB={dev.get('usb_type') or '?'}"
    )
    if assigned:
        print("  已分配:", ", ".join(f"{r}={sn}" for r, sn in assigned.items()))
    print("  请选择角色: [1] top  [2] top_435  [3] left  [4] right  [5] 自定义  [0/s/回车] 跳过")
    while True:
        choice = input("  输入选项: ").strip().lower()
        if choice in ("", "0", "s", "skip"):
            return None
        if choice in _PRESET_ROLES:
            return _PRESET_ROLES[choice]
        if choice in ("5", "other", "custom"):
            return _prompt_custom_role()
        if re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", choice):
            return choice
        print("  无效输入，请输入 1/2/3/4/5/0 或合法角色名。")


def _preview_with_pyrealsense2(
    idx: int,
    total: int,
    dev: Dict[str, str],
    assigned: Dict[str, str],
) -> Tuple[bool, Optional[str]]:
    """使用 pyrealsense2 打开实时画面并等待用户按键。返回 (backend_ok, selected_role)。"""
    try:
        import cv2
        import numpy as np
        import pyrealsense2 as rs  # type: ignore
    except ImportError:
        return False, None

    serial_no = dev["serial_no"]
    pipeline = rs.pipeline()
    rs_cfg = rs.config()
    rs_cfg.enable_device(serial_no)

    started = False
    for profile_args in (
        (rs.stream.color, 640, 480, rs.format.bgr8, 15),
        (rs.stream.color, 640, 480, rs.format.rgb8, 15),
        (rs.stream.color,),
    ):
        try:
            rs_cfg = rs.config()
            rs_cfg.enable_device(serial_no)
            rs_cfg.enable_stream(*profile_args)
            pipeline.start(rs_cfg)
            started = True
            break
        except Exception:
            continue

    if not started:
        return False, None

    win_name = f"XTrainer Hardware Select - SN {serial_no}"
    selected: Optional[str] = None
    ask_custom = False
    try:
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_name, 960, 540)
        while True:
            try:
                frames = pipeline.wait_for_frames(timeout_ms=2000)
            except Exception:
                continue
            color_frame = frames.get_color_frame()
            if not color_frame:
                continue
            img = np.asanyarray(color_frame.get_data())
            if color_frame.get_profile().format() == rs.format.rgb8:
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            shown = _draw_overlay(img, idx, total, dev, assigned)
            cv2.imshow(win_name, shown)
            key = cv2.waitKey(30) & 0xFF
            if key == 255:
                continue
            ch = chr(key).lower() if key < 128 else ""
            if key == 27 or ch in ("0", "s", "q"):
                selected = None
                break
            if ch in _PRESET_ROLES:
                selected = _PRESET_ROLES[ch]
                break
            if ch == "5":
                ask_custom = True
                break
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass
        try:
            cv2.destroyWindow(win_name)
            cv2.waitKey(1)
        except Exception:
            pass

    if ask_custom:
        selected = _prompt_custom_role()
    return True, selected


def _preview_with_ros2_node(
    idx: int,
    total: int,
    dev: Dict[str, str],
    assigned: Dict[str, str],
) -> Tuple[bool, Optional[str]]:
    """无 pyrealsense2 时，临时启动单路 realsense2_camera_node + rclpy 预览画面。"""
    try:
        import cv2
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image
    except ImportError:
        return False, None

    serial_no = dev["serial_no"]
    cmd = [
        "ros2",
        "run",
        "realsense2_camera",
        "realsense2_camera_node",
        "--ros-args",
        "-r",
        "__ns:=/_hw_select",
        "-r",
        "__node:=preview_cam",
        "-p",
        f"serial_no:='{serial_no}'",
        "-p",
        "enable_color:=true",
        "-p",
        "enable_depth:=false",
        "-p",
        "publish_tf:=false",
    ]
    try:
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
    except Exception:
        return False, None

    init_here = not rclpy.ok()
    if init_here:
        rclpy.init()

    node = rclpy.create_node("hardware_select_preview")
    bridge = CvBridge()
    latest: Dict[str, Any] = {"frame": None}
    lock = threading.Lock()

    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    def _cb(msg: Image) -> None:
        try:
            frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with lock:
                latest["frame"] = frame
        except Exception:
            pass

    node.create_subscription(Image, "/_hw_select/preview_cam/color/image_raw", _cb, qos)

    win_name = f"XTrainer Hardware Select - SN {serial_no}"
    selected: Optional[str] = None
    ask_custom = False
    deadline = time.monotonic() + 12.0
    got_frame = False

    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            with lock:
                if latest["frame"] is not None:
                    got_frame = True
                    break
            if proc.poll() is not None:
                break

        if not got_frame:
            return False, None

        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_name, 960, 540)
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            with lock:
                frame = latest["frame"]
            if frame is not None:
                cv2.imshow(win_name, _draw_overlay(frame, idx, total, dev, assigned))
            key = cv2.waitKey(30) & 0xFF
            if key == 255:
                continue
            ch = chr(key).lower() if key < 128 else ""
            if key == 27 or ch in ("0", "s", "q"):
                selected = None
                break
            if ch in _PRESET_ROLES:
                selected = _PRESET_ROLES[ch]
                break
            if ch == "5":
                ask_custom = True
                break
    finally:
        try:
            cv2.destroyWindow(win_name)
            cv2.waitKey(1)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if init_here:
            rclpy.try_shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass

    if ask_custom:
        selected = _prompt_custom_role()
    return True, selected


def _gui_available() -> bool:
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def configure_cameras(
    cfg: Dict[str, Any],
    use_gui: bool = True,
) -> None:
    """扫描在线 RealSense 相机，逐个打开画面并由用户分配角色。"""
    print("\n" + "=" * 64)
    print("步骤 2/2: 扫描在线 RealSense 摄像头并交互分配角色")
    print("=" * 64)

    cameras = cfg.setdefault("cameras", {})
    # 本轮先将所有已有相机标记为未启用（保留各自的标定参数与滤波配置）
    for cam_cfg in cameras.values():
        if isinstance(cam_cfg, dict):
            cam_cfg["enabled"] = False

    devices = get_online_realsense_devices()
    if devices is None:
        print(
            "  [WARN] 检测到 Intel USB 设备，但当前环境缺少 pyrealsense2 与 rs-enumerate-devices，"
            "无法自动枚举相机 SN。"
        )
        return

    if not devices:
        print("  [INFO] 当前未检测到任何在线的 RealSense 摄像头，所有相机保持 enabled=false。")
        return

    print(f"  检测到 {len(devices)} 台在线 RealSense 摄像头:")
    for i, d in enumerate(devices, 1):
        usb_note = f" (USB {d['usb_type']})" if d.get("usb_type") else ""
        warn_usb2 = " [WARN: USB 2.x 带宽受限!]" if str(d.get("usb_type", "")).startswith("2") else ""
        print(f"    {i}. {d.get('name', 'RealSense')} | SN={d['serial_no']}{usb_note}{warn_usb2}")

    can_gui = use_gui and _gui_available()
    if use_gui and not can_gui:
        print("  [INFO] 未检测到图形显示环境 (DISPLAY/WAYLAND_DISPLAY)，降级为终端选择模式。")

    assigned: Dict[str, str] = {}
    total = len(devices)
    for idx, dev in enumerate(devices, 1):
        role: Optional[str] = None
        if can_gui:
            ok, role = _preview_with_pyrealsense2(idx, total, dev, assigned)
            if not ok:
                ok, role = _preview_with_ros2_node(idx, total, dev, assigned)
            if not ok:
                print(
                    f"  [WARN] 无法打开相机 SN={dev['serial_no']} 图形预览，切换至终端选择。"
                )
                role = _prompt_role_terminal(idx, total, dev, assigned)
        else:
            role = _prompt_role_terminal(idx, total, dev, assigned)

        if not role:
            print(f"  -> 跳过相机 SN={dev['serial_no']}")
            continue

        if role in assigned:
            print(f"  [WARN] 角色 '{role}' 原已分配给 SN={assigned[role]}，现覆盖为 SN={dev['serial_no']}")
        assigned[role] = dev["serial_no"]

        if role in cameras and isinstance(cameras[role], dict):
            cam_cfg = cameras[role]
            cam_cfg["enabled"] = True
            cam_cfg["serial_no"] = dev["serial_no"]
            if dev.get("name"):
                cam_cfg["model"] = dev["name"]
        else:
            cameras[role] = make_default_camera_config(
                role=role,
                serial_no=dev["serial_no"],
                model=dev.get("name", ""),
                enabled=True,
            )
        print(f"  -> 已分配: {role} ({cameras[role]['camera_name']}) = SN {dev['serial_no']}")


def _print_summary(cfg: Dict[str, Any], cfg_path: Path, dry_run: bool) -> None:
    print("\n" + "=" * 64)
    print("硬件配置汇总" + (" (DRY-RUN, 未写入文件)" if dry_run else f" -> {cfg_path}"))
    print("=" * 64)
    gcfg = cfg.get("grippers", {})
    print("[夹爪]")
    for side in ("left", "right"):
        sc = gcfg.get(side, {})
        status = "ENABLED " if sc.get("enabled") else "DISABLED"
        print(
            f"  - {side:5s}: {status} | ID={sc.get('servo_id')} | "
            f"port={sc.get('port')} | by_id={sc.get('serial_by_id') or '-'}"
        )

    print("[相机]")
    for role, cc in cfg.get("cameras", {}).items():
        status = "ENABLED " if cc.get("enabled") else "DISABLED"
        print(
            f"  - {role:10s}: {status} | name={cc.get('camera_name')} | "
            f"SN={cc.get('serial_no') or '-'} | profile={cc.get('color_profile')}"
        )


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="XTrainer 硬件自动识别与配置向导（夹爪串口按 ID 识别 + 在线 RealSense 画面选角）"
    )
    parser.add_argument("--config", type=str, default=None, help="指定 hardware_config.yaml 路径")
    parser.add_argument("--skip-grippers", action="store_true", help="跳过夹爪串口识别")
    parser.add_argument("--skip-cameras", action="store_true", help="跳过 RealSense 相机选择")
    parser.add_argument("--no-gui", action="store_true", help="禁用 OpenCV 弹窗，仅在终端选择")
    parser.add_argument("--dry-run", action="store_true", help="仅扫描与演练，不写回配置文件")
    args = parser.parse_args(argv)

    cfg_path = resolve_hardware_config_path(args.config)
    cfg = load_hardware_config(cfg_path)
    print(f"使用硬件配置文件: {cfg_path}")

    if not args.skip_grippers:
        configure_grippers(cfg, interactive=not args.dry_run)

    if not args.skip_cameras:
        configure_cameras(cfg, use_gui=not args.no_gui)

    if not args.dry_run:
        saved = save_hardware_config(cfg, cfg_path)
        _print_summary(cfg, saved, dry_run=False)
    else:
        _print_summary(cfg, cfg_path, dry_run=True)

    return 0


if __name__ == "__main__":
    sys.exit(main())
