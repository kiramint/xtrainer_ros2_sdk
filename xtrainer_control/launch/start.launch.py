"""XTrainer 顶层启动文件。

从统一硬件配置文件 (hardware_config.yaml) 读取双臂、夹爪与相机配置:
  1. 启动双臂驱动 + robot_state_publisher + xtrainer_bridge
  2. 启动双臂夹爪驱动节点 (支持按舵机 ID 动态核验串口)
  3. 仅启动 enabled=true 且当前 USB 在线的 RealSense 相机及其 depth_image_proc 点云节点
     (离线或禁用的相机不启动，避免 libusb 轮询与 USB/DDS 带宽浪费)
  4. 自动发布已存在的手眼标定 .calib 静态 TF

用法:
  ros2 launch xtrainer_control start.launch.py
  ros2 launch xtrainer_control start.launch.py check_online:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from xtrainer_control.hardware_config import (
    build_realsense_launch_args,
    get_online_realsense_devices,
    load_hardware_config,
)


def _make_pc_node(camera_name: str) -> Node:
    """为指定相机创建 depth_image_proc/point_cloud_xyzrgb 节点。"""
    return Node(
        package="depth_image_proc",
        executable="point_cloud_xyzrgb_node",
        name=f"{camera_name}_point_cloud_xyzrgb",
        namespace=f"/camera/{camera_name}",
        remappings=[
            ("depth_registered/image_rect", "aligned_depth_to_color/image_raw"),
            ("rgb/image_rect_color", "color/image_raw"),
            ("rgb/camera_info", "color/camera_info"),
            ("points", "depth/color/points"),
        ],
        output="screen",
    )


def _launch_setup(context, *args, **kwargs):
    check_online = LaunchConfiguration("check_online").perform(context).strip().lower() == "true"
    cfg = load_hardware_config()

    actions = []

    # ================================================================
    # 1. XTrainer 机械臂驱动 (抱闸由 cr_robot_ros2_node 自行管理)
    # ================================================================
    actions.append(
        IncludeLaunchDescription(
            os.path.join(
                get_package_share_directory("cr_robot_ros2"),
                "launch",
                "xtrainer.launch.py",
            )
        )
    )

    # ================================================================
    # 2. 双臂夹爪节点 (参数来自 hardware_config.yaml, 支持按 ID 寻址)
    # ================================================================
    gcfg = cfg.get("grippers", {})
    left_g = gcfg.get("left", {})
    right_g = gcfg.get("right", {})
    if bool(left_g.get("enabled", True)) or bool(right_g.get("enabled", True)):
        g_ns = str(gcfg.get("namespace", "gripper"))
        actions.append(
            Node(
                package="xtrainer_gripper",
                executable="gripper_node",
                name=g_ns,
                namespace=g_ns,
                output="screen",
                parameters=[{
                    "baudrate": int(gcfg.get("baudrate", 1000000)),
                    "publish_rate": float(gcfg.get("publish_rate", 20.0)),
                    "torque_limit": int(gcfg.get("torque_limit", 300)),
                    "auto_detect_by_id": bool(gcfg.get("auto_detect_by_id", True)),
                    "left_enabled": bool(left_g.get("enabled", True)),
                    "left_port": str(left_g.get("port", "/dev/ttyUSB0")),
                    "left_serial_by_id": str(left_g.get("serial_by_id", "")),
                    "left_servo_id": int(left_g.get("servo_id", 21)),
                    "left_servo_min_pos": int(left_g.get("min_pos", 1981)),
                    "left_servo_max_pos": int(left_g.get("max_pos", 3069)),
                    "right_enabled": bool(right_g.get("enabled", True)),
                    "right_port": str(right_g.get("port", "/dev/ttyUSB1")),
                    "right_serial_by_id": str(right_g.get("serial_by_id", "")),
                    "right_servo_id": int(right_g.get("servo_id", 22)),
                    "right_servo_min_pos": int(right_g.get("min_pos", 1981)),
                    "right_servo_max_pos": int(right_g.get("max_pos", 3069)),
                }],
            )
        )
    else:
        actions.append(LogInfo(msg="[start.launch] 左右夹爪均已禁用，跳过 gripper_node"))

    # ================================================================
    # 3. RealSense 相机 (仅启动 enabled 且在线的相机) + depth_image_proc + 手眼 TF
    # ================================================================
    online_devs = get_online_realsense_devices() if check_online else None
    online_serials = {d["serial_no"] for d in online_devs} if online_devs is not None else None
    if check_online:
        if online_serials is None:
            actions.append(
                LogInfo(msg="[start.launch] 无法探测 USB 在线 RealSense 列表，按 hardware_config.yaml enabled 字段启动")
            )
        else:
            actions.append(
                LogInfo(msg=f"[start.launch] 当前在线 RealSense SN: {sorted(online_serials)}")
            )

    rs_launch_path = os.path.join(
        get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py"
    )
    eh_publish_path = os.path.join(
        get_package_share_directory("easy_handeye2"), "launch", "publish.launch.py"
    )

    for role, cam_cfg in cfg.get("cameras", {}).items():
        if not isinstance(cam_cfg, dict):
            continue
        camera_name = str(cam_cfg.get("camera_name", f"camera_{role}")).strip()
        serial_no = str(cam_cfg.get("serial_no", "")).strip()
        enabled = bool(cam_cfg.get("enabled", False))

        # 若对应标定文件存在，发布手眼标定静态 TF
        calib_cfg = cam_cfg.get("calibration", {}) or {}
        calib_name = str(calib_cfg.get("name", f"{role}_cam_cal")).strip()
        calib_file = os.path.expanduser(
            f"~/.ros2/easy_handeye2/calibrations/{calib_name}.calib"
        )
        if os.path.exists(calib_file):
            actions.append(
                IncludeLaunchDescription(
                    eh_publish_path,
                    launch_arguments={"name": calib_name}.items(),
                )
            )

        if not enabled or not serial_no:
            actions.append(
                LogInfo(
                    msg=f"[start.launch] 跳过相机 {role} ({camera_name}): enabled={enabled}, serial_no={serial_no or 'empty'}"
                )
            )
            continue

        if online_serials is not None and serial_no not in online_serials:
            actions.append(
                LogInfo(
                    msg=f"[start.launch] [WARN] 相机 {role} ({camera_name}, SN={serial_no}) 当前不在线，跳过启动"
                )
            )
            continue

        actions.append(
            LogInfo(
                msg=f"[start.launch] 启动相机 {role} ({camera_name}, SN={serial_no}, profile={cam_cfg.get('color_profile', '1280x720x15')})"
            )
        )
        actions.append(
            IncludeLaunchDescription(
                rs_launch_path,
                launch_arguments=build_realsense_launch_args(cam_cfg).items(),
            )
        )
        if bool(cam_cfg.get("enable_pointcloud", True)):
            actions.append(_make_pc_node(camera_name))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "check_online",
            default_value="true",
            description="为 true 时仅启动当前 USB 在线的 RealSense 相机，不在线的相机跳过启动",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
