#!/usr/bin/env python3
"""XTrainer 统一硬件配置加载、保存与在线 RealSense 探测工具。"""

from __future__ import annotations

import copy
import os
import re
import shutil
import subprocess
from pathlib import Path
from typing import Any, Dict, List, Optional, Union

import yaml

ENV_CONFIG_PATH = "XTRAINER_HARDWARE_CONFIG"

DEFAULT_HARDWARE_CONFIG: Dict[str, Any] = {
    "arms": {
        "Arm1": {
            "side": "left",
            "ip_address": "192.168.5.1",
            "robot_type": "nova2",
            "trajectory_duration": 0.3,
            "robot_node_name": "dobot_bringup_ros2",
            "joint_names": ["J1_1", "J1_2", "J1_3", "J1_4", "J1_5", "J1_6"],
            "publish_rate": 50.0,
            "auto_enable": True,
            "auto_enable_timeout": 60.0,
        },
        "Arm2": {
            "side": "right",
            "ip_address": "192.168.5.2",
            "robot_type": "nova2",
            "trajectory_duration": 0.3,
            "robot_node_name": "robot_node_name2",
            "joint_names": ["J2_1", "J2_2", "J2_3", "J2_4", "J2_5", "J2_6"],
            "publish_rate": 50.0,
            "auto_enable": True,
            "auto_enable_timeout": 60.0,
        },
    },
    "robot_state_publisher": {
        "publish_frequency": 50.0,
    },
    "grippers": {
        "namespace": "gripper",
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
    },
    "aruco": {
        "marker_id": 99,
        "marker_size": 0.078,
        "corner_refinement": "LINES",
    },
    "cameras": {
        "top": {
            "enabled": True,
            "serial_no": "412622270884",
            "camera_name": "camera_top",
            "model": "",
            "color_profile": "1280x720x15",
            "depth_profile": "1280x720x15",
            "enable_filters": True,
            "enable_pointcloud": True,
            "calibration": {
                "type": "eye_on_base",
                "name": "top_cam_cal",
                "robot_base_frame": "base_link",
                "robot_effector_frame": "L1_6",
                "tracking_base_frame": "camera_top_link",
                "tracking_marker_frame": "aruco_marker_top",
            },
        },
        "top_435": {
            "enabled": False,
            "serial_no": "233522074322",
            "camera_name": "camera_top_435",
            "model": "D435",
            "color_profile": "1280x720x15",
            "depth_profile": "1280x720x15",
            "enable_filters": False,
            "enable_pointcloud": True,
            "calibration": {
                "type": "eye_on_base",
                "name": "top_435_cam_cal",
                "robot_base_frame": "base_link",
                "robot_effector_frame": "L1_6",
                "tracking_base_frame": "camera_top_435_link",
                "tracking_marker_frame": "aruco_marker_top_435",
            },
        },
        "left": {
            "enabled": True,
            "serial_no": "412622272023",
            "camera_name": "camera_left",
            "model": "",
            "color_profile": "1280x720x15",
            "depth_profile": "1280x720x15",
            "enable_filters": True,
            "enable_pointcloud": True,
            "calibration": {
                "type": "eye_in_hand",
                "name": "left_cam_cal",
                "robot_base_frame": "base_link",
                "robot_effector_frame": "L1_6",
                "tracking_base_frame": "camera_left_link",
                "tracking_marker_frame": "aruco_marker_left",
            },
        },
        "right": {
            "enabled": True,
            "serial_no": "412622270837",
            "camera_name": "camera_right",
            "model": "",
            "color_profile": "1280x720x15",
            "depth_profile": "1280x720x15",
            "enable_filters": True,
            "enable_pointcloud": True,
            "calibration": {
                "type": "eye_in_hand",
                "name": "right_cam_cal",
                "robot_base_frame": "base_link",
                "robot_effector_frame": "L2_6",
                "tracking_base_frame": "camera_right_link",
                "tracking_marker_frame": "aruco_marker_right",
            },
        },
    },
}


def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    merged = copy.deepcopy(base)
    for key, val in (override or {}).items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = copy.deepcopy(val)
    return merged


def _find_source_config_path() -> Optional[Path]:
    """沿着当前文件真实路径向上查找源码树中的 xtrainer_control/config/hardware_config.yaml。"""
    here = Path(os.path.realpath(__file__)).resolve()
    for parent in here.parents:
        direct = parent / "config" / "hardware_config.yaml"
        if parent.name == "xtrainer_control" and direct.is_file():
            return direct
        nested = parent / "xtrainer_control" / "config" / "hardware_config.yaml"
        if nested.is_file():
            return nested
    return None


def _get_share_config_path() -> Optional[Path]:
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory("xtrainer_control"))
        return share_dir / "config" / "hardware_config.yaml"
    except Exception:
        return None


def resolve_hardware_config_path(path: Optional[Union[str, Path]] = None) -> Path:
    """解析统一硬件配置文件路径。

    优先级:
      1. 显式传入的 path
      2. 环境变量 XTRAINER_HARDWARE_CONFIG
      3. 源码树中的 xtrainer_control/config/hardware_config.yaml
      4. ament_index 中的 share/xtrainer_control/config/hardware_config.yaml
    """
    if path is not None:
        return Path(path).expanduser().resolve()

    env_path = os.environ.get(ENV_CONFIG_PATH, "").strip()
    if env_path:
        return Path(env_path).expanduser().resolve()

    src_path = _find_source_config_path()
    if src_path is not None:
        return src_path

    share_path = _get_share_config_path()
    if share_path is not None:
        return share_path

    # 兜底返回相对于本文件的源码路径
    return Path(os.path.realpath(__file__)).resolve().parents[1] / "config" / "hardware_config.yaml"


def load_hardware_config(path: Optional[Union[str, Path]] = None) -> Dict[str, Any]:
    """加载硬件配置，缺失字段自动用默认值补全。"""
    cfg_path = resolve_hardware_config_path(path)
    if not cfg_path.is_file():
        return copy.deepcopy(DEFAULT_HARDWARE_CONFIG)

    with open(cfg_path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f) or {}

    if not isinstance(raw, dict):
        return copy.deepcopy(DEFAULT_HARDWARE_CONFIG)

    # cameras 采用以用户配置文件为主、同时补齐每项默认子键的策略
    merged = _deep_merge(DEFAULT_HARDWARE_CONFIG, raw)
    if isinstance(raw.get("cameras"), dict):
        cameras: Dict[str, Any] = {}
        for role, cam_raw in raw["cameras"].items():
            if not isinstance(cam_raw, dict):
                continue
            base_cam = DEFAULT_HARDWARE_CONFIG["cameras"].get(
                role, make_default_camera_config(role)
            )
            cameras[role] = _deep_merge(base_cam, cam_raw)
        merged["cameras"] = cameras
    return merged


def make_default_camera_config(
    role: str,
    serial_no: str = "",
    model: str = "",
    enabled: bool = True,
) -> Dict[str, Any]:
    """为自定义相机角色生成默认配置模板。"""
    clean_role = role.strip()
    camera_name = clean_role if clean_role.startswith("camera_") else f"camera_{clean_role}"
    short_role = clean_role[len("camera_"):] if clean_role.startswith("camera_") else clean_role
    is_435 = "435" in short_role.lower() or "435" in model.lower()
    is_eih = short_role in ("left", "right")
    effector = "L2_6" if short_role == "right" else "L1_6"
    return {
        "enabled": bool(enabled),
        "serial_no": str(serial_no).strip(),
        "camera_name": camera_name,
        "model": str(model).strip(),
        "color_profile": "1280x720x15",
        "depth_profile": "1280x720x15",
        "enable_filters": not is_435,
        "enable_pointcloud": True,
        "calibration": {
            "type": "eye_in_hand" if is_eih else "eye_on_base",
            "name": f"{short_role}_cam_cal",
            "robot_base_frame": "base_link",
            "robot_effector_frame": effector,
            "tracking_base_frame": f"{camera_name}_link",
            "tracking_marker_frame": f"aruco_marker_{short_role}",
        },
    }


def save_hardware_config(
    cfg: Dict[str, Any], path: Optional[Union[str, Path]] = None
) -> Path:
    """保存硬件配置到目标文件；若 install/share 下存在独立副本则一并同步。"""
    target = resolve_hardware_config_path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    header = (
        "# XTrainer 统一硬件配置文件\n"
        "# 可由 `python3 scripts/hardware_select.py` 自动更新，也可手动编辑。\n\n"
    )
    body = yaml.safe_dump(
        cfg,
        sort_keys=False,
        allow_unicode=True,
        default_flow_style=False,
    )
    tmp_path = target.with_suffix(".yaml.tmp")
    with open(tmp_path, "w", encoding="utf-8") as f:
        f.write(header)
        f.write(body)
    os.replace(tmp_path, target)

    # 仅在未显式指定外部路径时，同步可能存在的非软链 install share 副本
    if path is None and not os.environ.get(ENV_CONFIG_PATH, "").strip():
        share_path = _get_share_config_path()
        if share_path is not None and share_path.exists():
            try:
                if not os.path.samefile(target, share_path):
                    shutil.copy2(target, share_path)
            except OSError:
                pass

    return target


def has_intel_usb_devices() -> bool:
    """快速检查 sysfs 中是否存在 Intel (0x8086) USB 设备 (<1ms)。"""
    usb_root = Path("/sys/bus/usb/devices")
    if not usb_root.is_dir():
        return True
    try:
        for entry in usb_root.iterdir():
            vendor_file = entry / "idVendor"
            if vendor_file.is_file():
                try:
                    if vendor_file.read_text(encoding="utf-8", errors="ignore").strip().lower() == "8086":
                        return True
                except OSError:
                    continue
    except OSError:
        return True
    return False


def _parse_rs_enumerate_short(output: str) -> List[Dict[str, str]]:
    """解析 `rs-enumerate-devices -s` 的紧凑输出。"""
    devices: List[Dict[str, str]] = []
    seen = set()
    for line in output.splitlines():
        stripped = line.strip()
        if not stripped or stripped.lower().startswith("device name"):
            continue
        # 典型行: "Intel RealSense D435    233522074322    05.13.00.50"
        match = re.search(r"\b(\d{10,14})\b", stripped)
        if not match:
            continue
        serial_no = match.group(1)
        if serial_no in seen:
            continue
        seen.add(serial_no)
        name_part = stripped[: match.start()].strip() or "Intel RealSense"
        devices.append({
            "serial_no": serial_no,
            "name": name_part,
            "usb_type": "",
        })
    return devices


def get_online_realsense_devices() -> Optional[List[Dict[str, str]]]:
    """枚举当前在线的 RealSense 设备列表。

    Returns:
        - list[dict]: 成功枚举，每项含 serial_no / name / usb_type（无设备时返回 []）
        - None: 检测到 Intel USB 设备，但 pyrealsense2 与 rs-enumerate-devices 均不可用
    """
    if not has_intel_usb_devices():
        return []

    # 1) 优先使用 pyrealsense2
    try:
        import pyrealsense2 as rs  # type: ignore

        ctx = rs.context()
        result: List[Dict[str, str]] = []
        for dev in ctx.query_devices():
            serial_no = ""
            name = "Intel RealSense"
            usb_type = ""
            try:
                serial_no = str(dev.get_info(rs.camera_info.serial_number)).strip()
            except Exception:
                pass
            try:
                name = str(dev.get_info(rs.camera_info.name)).strip()
            except Exception:
                pass
            try:
                usb_type = str(dev.get_info(rs.camera_info.usb_type_descriptor)).strip()
            except Exception:
                pass
            if serial_no:
                result.append({
                    "serial_no": serial_no,
                    "name": name,
                    "usb_type": usb_type,
                })
        return result
    except Exception:
        pass

    # 2) 回退使用 /opt/ros/jazzy/bin/rs-enumerate-devices -s
    rs_enum = shutil.which("rs-enumerate-devices")
    if rs_enum is None and Path("/opt/ros/jazzy/bin/rs-enumerate-devices").is_file():
        rs_enum = "/opt/ros/jazzy/bin/rs-enumerate-devices"
    if rs_enum is not None:
        try:
            proc = subprocess.run(
                [rs_enum, "-s"],
                capture_output=True,
                text=True,
                timeout=4.0,
                check=False,
            )
            if proc.returncode == 0:
                return _parse_rs_enumerate_short(proc.stdout)
        except Exception:
            pass

    return None


def build_realsense_launch_args(
    cam_cfg: Dict[str, Any],
    enable_pointcloud_override: Optional[bool] = None,
) -> Dict[str, str]:
    """将单个相机配置字典转换为 realsense2_camera/launch/rs_launch.py 参数字典。"""
    serial_no = str(cam_cfg.get("serial_no", "")).strip()
    # rs_launch.py 通过 YAML 解析字符串参数，纯数字 SN 必须加单引号包裹
    quoted_sn = f"'{serial_no}'" if serial_no else "''"
    camera_name = str(cam_cfg.get("camera_name", "camera_top")).strip()
    color_profile = str(cam_cfg.get("color_profile", "1280x720x15")).strip()
    depth_profile = str(cam_cfg.get("depth_profile", "1280x720x15")).strip()
    enable_filters = bool(cam_cfg.get("enable_filters", True))
    pc_enable = (
        bool(enable_pointcloud_override)
        if enable_pointcloud_override is not None
        else False
    )

    args: Dict[str, str] = {
        "serial_no": quoted_sn,
        "camera_name": camera_name,
        "camera_namespace": "camera",
        "enable_depth": "true",
        "enable_color": "true",
        "enable_infra": "false",
        "enable_infra1": "false",
        "pointcloud.enable": "true" if pc_enable else "false",
        "pointcloud.ordered_pc": "true",
        "pointcloud.allow_no_texture_points": "false",
        "decimation_filter.enable": "true" if enable_filters else "false",
        "spatial_filter.enable": "true" if enable_filters else "false",
        "temporal_filter.enable": "true" if enable_filters else "false",
        "hole_filling_filter.enable": "true" if enable_filters else "false",
        "align_depth.enable": "true",
        "colorizer.enable": "false",
        "rgb_camera.color_profile": color_profile,
        "depth_module.depth_profile": depth_profile,
        "depth_module.color_profile": color_profile,
        "depth_module.infra_profile": depth_profile,
        "publish_tf": "true",
        "tf_publish_rate": "0.0",
        "output": "screen",
        "log_level": "info",
    }
    return args
