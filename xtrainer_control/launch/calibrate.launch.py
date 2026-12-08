"""统一手眼标定一键启动文件 (通过 side 区分 top / top_435 / left / right / 自定义角色)。

一键编排以下组件:
  1. XTrainer 机械臂驱动 (xtrainer.launch.py, 可由 start_driver:=false 关闭)
  2. 自动使能并进入拖拽示教模式 (enable_and_drag, 可由 auto_drag:=false 关闭)
  3. 目标侧 RealSense 相机 (从 hardware_config.yaml 读取 serial_no 与分辨率配置)
  4. aruco_ros single 检测节点 (image_is_rectified:=False)
  5. easy_handeye2 calibrate.launch.py
  6. rqt_image_view 监控 /aruco_single/result (可由 use_image_view:=false 关闭)

用法:
  ros2 launch xtrainer_control calibrate.launch.py side:=top
  ros2 launch xtrainer_control calibrate.launch.py side:=top_435
  ros2 launch xtrainer_control calibrate.launch.py side:=left
  ros2 launch xtrainer_control calibrate.launch.py side:=right
  ros2 launch xtrainer_control calibrate.launch.py side:=top start_driver:=false auto_drag:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from xtrainer_control.hardware_config import (
    build_realsense_launch_args,
    load_hardware_config,
)


def _launch_setup(context, *args, **kwargs):
    side = LaunchConfiguration("side").perform(context).strip()
    start_driver = LaunchConfiguration("start_driver").perform(context).strip().lower() == "true"
    auto_drag = LaunchConfiguration("auto_drag").perform(context).strip().lower() == "true"
    use_image_view = LaunchConfiguration("use_image_view").perform(context).strip().lower() == "true"

    cfg = load_hardware_config()
    cameras = cfg.get("cameras", {})
    if side not in cameras:
        valid = ", ".join(sorted(cameras.keys()))
        raise RuntimeError(f"未知的标定相机 side='{side}'，可选值: {valid}")

    cam_cfg = cameras[side]
    calib_cfg = cam_cfg.get("calibration", {}) or {}
    aruco_cfg = cfg.get("aruco", {}) or {}
    camera_name = str(cam_cfg.get("camera_name", f"camera_{side}")).strip()
    serial_no = str(cam_cfg.get("serial_no", "")).strip()

    tracking_base_frame = str(calib_cfg.get("tracking_base_frame", f"{camera_name}_link"))
    tracking_marker_frame = str(calib_cfg.get("tracking_marker_frame", f"aruco_marker_{side}"))
    calib_type = str(calib_cfg.get("type", "eye_in_hand" if side in ("left", "right") else "eye_on_base"))
    calib_name = str(calib_cfg.get("name", f"{side}_cam_cal"))
    robot_base_frame = str(calib_cfg.get("robot_base_frame", "base_link"))
    robot_effector_frame = str(
        calib_cfg.get("robot_effector_frame", "L2_6" if side == "right" else "L1_6")
    )

    aruco_single_params = {
        "image_is_rectified": False,
        "marker_id": int(aruco_cfg.get("marker_id", 99)),
        "marker_size": float(aruco_cfg.get("marker_size", 0.078)),
        "reference_frame": tracking_base_frame,
        # 彩色图像的 PnP 结果位于彩色光学坐标系；aruco_ros 再通过
        # RealSense 发布的固定 TF 将 marker pose 转到 reference_frame。
        "camera_frame": f"{camera_name}_color_optical_frame",
        "marker_frame": tracking_marker_frame,
        "corner_refinement": str(aruco_cfg.get("corner_refinement", "LINES")),
    }

    actions = [
        LogInfo(
            msg=(
                f"[calibrate.launch] side={side} ({camera_name}, SN={serial_no or 'auto'}), "
                f"type={calib_type}, name={calib_name}, effector={robot_effector_frame}, "
                f"start_driver={start_driver}, auto_drag={auto_drag}, use_image_view={use_image_view}"
            )
        )
    ]

    # 1. 机械臂驱动
    if start_driver:
        actions.append(
            IncludeLaunchDescription(
                os.path.join(
                    get_package_share_directory("cr_robot_ros2"),
                    "launch",
                    "xtrainer.launch.py",
                )
            )
        )

    # 2. 自动使能并进入拖拽示教模式
    if auto_drag:
        actions.append(
            Node(
                package="xtrainer_control",
                executable="enable_and_drag",
                name="calibrate_auto_drag",
                output="screen",
                parameters=[{
                    "arm": "both",
                    "namespaces": ["Arm1", "Arm2"],
                    "timeout": 90.0,
                }],
            )
        )

    # 3. 目标 RealSense 相机 (标定阶段关闭点云以降负载)
    actions.append(
        IncludeLaunchDescription(
            os.path.join(
                get_package_share_directory("realsense2_camera"),
                "launch",
                "rs_launch.py",
            ),
            launch_arguments=build_realsense_launch_args(
                cam_cfg, enable_pointcloud_override=False
            ).items(),
        )
    )

    # 4. ArUco 检测节点
    actions.append(
        Node(
            package="aruco_ros",
            executable="single",
            name="aruco_single",
            output="screen",
            parameters=[aruco_single_params],
            remappings=[
                ("/camera_info", f"/camera/{camera_name}/color/camera_info"),
                ("/image", f"/camera/{camera_name}/color/image_raw"),
            ],
        )
    )

    # 5. easy_handeye2 标定节点 + RQT 界面
    actions.append(
        IncludeLaunchDescription(
            os.path.join(
                get_package_share_directory("easy_handeye2"),
                "launch",
                "calibrate.launch.py",
            ),
            launch_arguments={
                "calibration_type": calib_type,
                "name": calib_name,
                "robot_base_frame": robot_base_frame,
                "robot_effector_frame": robot_effector_frame,
                "tracking_base_frame": tracking_base_frame,
                "tracking_marker_frame": tracking_marker_frame,
            }.items(),
        )
    )

    # 6. 自动弹出 rqt_image_view 监控 /aruco_single/result
    if use_image_view:
        actions.append(
            Node(
                package="rqt_image_view",
                executable="rqt_image_view",
                name="aruco_result_viewer",
                arguments=["/aruco_single/result"],
                output="log",
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "side",
            default_value="top",
            description="待标定相机角色: top | top_435 | left | right (或 hardware_config.yaml 中自定义键名)",
        ),
        DeclareLaunchArgument(
            "start_driver",
            default_value="true",
            description="是否自动启动 XTrainer 机械臂驱动 (true | false)",
        ),
        DeclareLaunchArgument(
            "auto_drag",
            default_value="true",
            description="驱动就绪后是否自动使能并进入拖拽示教模式 (true | false)",
        ),
        DeclareLaunchArgument(
            "use_image_view",
            default_value="true",
            description="是否自动启动 rqt_image_view 监控 /aruco_single/result (true | false)",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
