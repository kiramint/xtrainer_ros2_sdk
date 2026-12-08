"""启动 XTrainer 双臂夹爪驱动节点 (默认从统一配置文件 hardware_config.yaml 加载)。"""

import os

from launch import LaunchDescription
from launch_ros.actions import Node


def _load_gripper_config():
    defaults = {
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
    }
    try:
        from xtrainer_control.hardware_config import load_hardware_config

        cfg = load_hardware_config()
        gcfg = cfg.get("grippers")
        if isinstance(gcfg, dict):
            defaults.update({k: v for k, v in gcfg.items() if k not in ("left", "right")})
            for side in ("left", "right"):
                if isinstance(gcfg.get(side), dict):
                    defaults[side].update(gcfg[side])
    except Exception:
        pass
    return defaults


def generate_launch_description():
    gcfg = _load_gripper_config()
    left = gcfg["left"]
    right = gcfg["right"]

    ns = os.getenv("GRIPPER_NS", str(gcfg.get("namespace", "gripper")))

    left_port = os.getenv("GRIPPER_LEFT_PORT", str(left.get("port", "/dev/ttyUSB0")))
    left_id = int(os.getenv("GRIPPER_LEFT_ID", str(left.get("servo_id", 21))))
    left_min = int(os.getenv("GRIPPER_LEFT_MIN", str(left.get("min_pos", 1981))))
    left_max = int(os.getenv("GRIPPER_LEFT_MAX", str(left.get("max_pos", 3069))))

    right_port = os.getenv("GRIPPER_RIGHT_PORT", str(right.get("port", "/dev/ttyUSB1")))
    right_id = int(os.getenv("GRIPPER_RIGHT_ID", str(right.get("servo_id", 22))))
    right_min = int(os.getenv("GRIPPER_RIGHT_MIN", str(right.get("min_pos", 1981))))
    right_max = int(os.getenv("GRIPPER_RIGHT_MAX", str(right.get("max_pos", 3069))))

    gripper_node = Node(
        package="xtrainer_gripper",
        executable="gripper_node",
        name=ns,
        namespace=ns,
        output="screen",
        parameters=[{
            "baudrate": int(gcfg.get("baudrate", 1000000)),
            "publish_rate": float(gcfg.get("publish_rate", 20.0)),
            "torque_limit": int(gcfg.get("torque_limit", 300)),
            "auto_detect_by_id": bool(gcfg.get("auto_detect_by_id", True)),
            "left_enabled": bool(left.get("enabled", True)),
            "left_port": left_port,
            "left_serial_by_id": str(left.get("serial_by_id", "")),
            "left_servo_id": left_id,
            "left_servo_min_pos": left_min,
            "left_servo_max_pos": left_max,
            "right_enabled": bool(right.get("enabled", True)),
            "right_port": right_port,
            "right_serial_by_id": str(right.get("serial_by_id", "")),
            "right_servo_id": right_id,
            "right_servo_min_pos": right_min,
            "right_servo_max_pos": right_max,
        }],
    )

    return LaunchDescription([gripper_node])
