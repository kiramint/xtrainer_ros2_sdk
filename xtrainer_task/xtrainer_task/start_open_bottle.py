"""Entry point for xtrainer_task — robot movement using MoveIt.

Configs (URDF, SRDF, ompl_planning, etc.) are expected to be loaded
from ROS 2 parameters, which are set by the launch file:
    ros2 launch xtrainer_task start.launch.py

Usage
-----
    ros2 launch xtrainer_task start.launch.py
"""


import math
import sys
import threading
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs
import tf2_ros
from geometry_msgs.msg import PointStamped, Pose
from moveit.planning import MoveItPy
from rclpy.callback_groups import (MutuallyExclusiveCallbackGroup,
                                   ReentrantCallbackGroup)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker

from xtrainer_gripper.gripper_control import GripperController
from xtrainer_task.dino_wrapper import DinoWrapper
from xtrainer_task.robot_move import Planner, RobotMover

_COLOR_ENCODINGS = {"bgr8", "rgb8"}
_DEPTH_ENCODINGS = {"16UC1", "mono16"}

# 彩色 / 对齐深度话题模板
_COLOR_TOPIC_TEMPLATE = "/camera/{name}/color/image_raw"
_DEPTH_TOPIC_TEMPLATE = "/camera/{name}/aligned_depth_to_color/image_raw"

_CAMERA_NAMES = ("camera_top", "camera_left", "camera_right")
_SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

_CAP_TURN_DEG = 180.0
_CAP_TURN_COUNT = 4
_CAP_GRIPPER_SETTLE_SEC = 1.0
_CAP_LIFT_DISTANCE_M = 0.05

_CAMERA_OPTICAL_FRAMES: Dict[str, str] = {
    "camera_top": "camera_top_color_optical_frame",
    "camera_left": "camera_left_color_optical_frame",
    "camera_right": "camera_right_color_optical_frame",
}


class XTrainerTask(Node):
    def __init__(self):
        super().__init__("xtrainer_task")

        # MoveItPy reads configs from the parameter server (set by launch file)
        self._moveit = MoveItPy(node_name='xtrainer_task_moveit')
        self.mover = RobotMover(self._moveit, self)

        # Give MoveIt some time to receive latest /joint_states and TF
        self.get_logger().info('Waiting for MoveIt state to populate …')
        time.sleep(2.0)

        # DINO 检测器
        self.dino = DinoWrapper(
            device='cuda', box_threshold=0.35, text_threshold=0.25,
        )

        # 夹爪
        self.gripper = GripperController(self)

        # ── 各相机最新帧快照 (单锁, 每帧覆盖) ──
        self._snapshots: Dict[str, dict] = {}
        self._snapshots_lock = threading.Lock()

        # ── 相机内参缓存 (camera_name → CameraInfo) ──
        self._camera_infos: Dict[str, CameraInfo] = {}
        self._camera_info_lock = threading.Lock()

        # ── TF2 缓冲与监听器 ──
        self._tf_buffer = tf2_ros.Buffer(
            cache_time=rclpy.duration.Duration(seconds=120)
        )
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._camera_cb_group = ReentrantCallbackGroup()   # 相机回调组，允许并发/独立于 launch
        self._launch_cb_group = MutuallyExclusiveCallbackGroup()  # launch 定时器单独一组


        # 为三个相机分别订阅彩色、对齐深度 & 内参话题
        for name in _CAMERA_NAMES:
            color_topic = _COLOR_TOPIC_TEMPLATE.format(name=name)
            self.create_subscription(
                Image, color_topic,
                lambda msg, cam=name: self._color_callback(cam, msg),
                _SENSOR_QOS,
                callback_group=self._camera_cb_group,
            )
            self.get_logger().info(f"Subscribed color: {color_topic}")

            depth_topic = _DEPTH_TOPIC_TEMPLATE.format(name=name)
            self.create_subscription(
                Image, depth_topic,
                lambda msg, cam=name: self._depth_callback(cam, msg),
                _SENSOR_QOS,
                callback_group=self._camera_cb_group,
            )
            self.get_logger().info(f"Subscribed depth: {depth_topic}")

            info_topic = f"/camera/{name}/color/camera_info"
            self.create_subscription(
                CameraInfo, info_topic,
                lambda msg, cam=name: self._camera_info_callback(cam, msg),
                10,
                callback_group=self._camera_cb_group,
            )
            self.get_logger().info(f"Subscribed camera_info: {info_topic}")

        # ── 检测点 Marker 发布器 (RViz 可视化) ──
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._marker_pub = self.create_publisher(Marker, '/detection_marker', qos)

        self.get_logger().info('#################### All module initialized ######################')

        # Launch Task — 1s 后只执行一次 (Jazzy 已移除 oneshot 参数，回调内 cancel 替代)
        self._launch_timer = self.create_timer(
            1.0, 
            self._on_launch_timer,
            callback_group=self._launch_cb_group
        )

    # ------------------------------------------------------------------
    # Controll Task ####################################################
    # ------------------------------------------------------------------

    def _on_launch_timer(self):
        """One-shot timer callback — cancels timer after first invocation."""
        self._launch_timer.cancel()
        self.launch()

    def launch(self):

        self.gripper.open_both()

        """
        Step 1: Approach
        """

        left_arm_z_axis = 0.0

        # Panning Loop
        while rclpy.ok():
            # Capture Loop
            while rclpy.ok():
                image_top = self.get_latest_color("camera_top")

                if image_top is None:
                    self.get_logger().error("No top camera image available.")
                    time.sleep(0.05)
                    continue

                result = self.dino.detect(image_top, "bottle")

                if len(result.boxes) == 0:
                    self.get_logger().warn("No bottle detected in top camera.")
                    cv2.imshow("Detection Result", image_top)
                    cv2.waitKey(1)
                    time.sleep(0.05)
                    continue

                try:
                    annotated_image = self.dino.annotate(image_top, result, draw_mask=True)
                except Exception:
                    self.get_logger().warn("Bottle annotate failed, showing original image")
                    annotated_image = image_top

                cv2.imshow("Detection Result", annotated_image)
                cv2.waitKey(10)

                break

            mid_x = (result.boxes[0, 0] + result.boxes[0, 2]) / 2
            mid_y = (result.boxes[0, 1] + result.boxes[0, 3]) / 2

            self.get_logger().info(f"Mid pixel: ({mid_x}, {mid_y})")

            mid_coordinate = self.pixel_to_base_link("camera_top", mid_x, mid_y)

            if mid_coordinate is None:
                self.get_logger().error("Failed to compute 3D coordinate of bottle center.")
                continue

            self._publish_detection_marker(mid_coordinate)

            left_arm_z_axis = mid_coordinate[2]

            # 20cm away from bottle, 10 cm lower from top
            pose_prepare = Pose()
            pose_prepare.position.x = mid_coordinate[0] - 0.20 # offset
            pose_prepare.position.y = mid_coordinate[1]
            pose_prepare.position.z = mid_coordinate[2] - 0.05 # offset
            pose_prepare.orientation.x = -0.5022768378257751
            pose_prepare.orientation.y = 0.4977162480354309
            pose_prepare.orientation.z = -0.5023228526115417
            pose_prepare.orientation.w = 0.4976627230644226

            self.get_logger().info(f"############# Move to pose {pose_prepare} ###############")

            # move arm
            plan_result = self.mover.plan_pose('Arm1', pose_prepare, planner=Planner.ompl)

            if plan_result is None:
                self.get_logger().error("################### Moveit Planning Failed #################")
                continue

            break

        self.mover.execute(plan_result.trajectory)

        # 记录运动完成的时间戳，用于 Step 2 等待新帧
        step1_finish_time = self.get_clock().now()

        """
        Step 2: Grasp bottle
        """
        # Panning Loop
        while rclpy.ok():
            # Capture Loop — 等待 Arm1 移动后 camera_left 的新帧
            while rclpy.ok():
                image_left = self.get_latest_color("camera_left",
                                                   min_stamp=step1_finish_time)

                if image_left is None:
                    self.get_logger().error("No left camera image available.")
                    time.sleep(0.05)
                    continue

                result = self.dino.detect(image_left, "biggest cylinder")

                if len(result.boxes) == 0:
                    self.get_logger().warn("No bottle detected in left camera.")
                    cv2.imshow("Detection Result", image_left)
                    cv2.waitKey(10)
                    continue

                try:
                    annotated_image = self.dino.annotate(image_left, result, draw_mask=True)
                except Exception:
                    self.get_logger().warn("Bottle annotate failed, showing original image")
                    annotated_image = image_left

                cv2.imshow("Detection Result", annotated_image)
                cv2.waitKey(10)

                break

            mid_x = (result.boxes[0, 0] + result.boxes[0, 2]) / 2
            mid_y = (result.boxes[0, 1] + result.boxes[0, 3]) / 2

            self.get_logger().info(f"Mid pixel: ({mid_x}, {mid_y})")

            mid_coordinate = self.pixel_to_base_link("camera_left", mid_x, mid_y)

            if mid_coordinate is None:
                self.get_logger().error("Failed to compute 3D coordinate of bottle center.")
                continue

            self._publish_detection_marker(mid_coordinate)

            pose_approach = Pose()
            pose_approach.position.x = mid_coordinate[0]
            pose_approach.position.y = mid_coordinate[1]
            pose_approach.position.z = left_arm_z_axis - 0.05
            pose_approach.orientation.x = -0.5022768378257751
            pose_approach.orientation.y = 0.4977162480354309
            pose_approach.orientation.z = -0.5023228526115417
            pose_approach.orientation.w = 0.4976627230644226

            self.get_logger().info(f"############# Move to pose {pose_approach} ###############")

            # move arm
            plan_result = self.mover.plan_pose('Arm1', pose_approach, planner=Planner.pilz_lin)

            if plan_result is None:
                self.get_logger().error("################### Moveit Planning Failed #################")
                continue

            break

        self.mover.execute(plan_result.trajectory)

        self.gripper.close("left")

        """
        Step 3: Move right hand
        """

        # Panning Loop
        while rclpy.ok():

            # 20 cm upper from left tcp
            pose_pregrasp = pose_approach
            pose_pregrasp.position.z = pose_pregrasp.position.z + 0.2
            pose_pregrasp.orientation.x = 0.9999992251396179
            pose_pregrasp.orientation.y = 3.387355945960735e-06
            pose_pregrasp.orientation.z = -0.0012208677362650633
            pose_pregrasp.orientation.w = 5.662425792252179e-06

            self.get_logger().info(f"############# Move to pose {pose_pregrasp} ###############")

            # move arm
            plan_result = self.mover.plan_pose('Arm2', pose_pregrasp, planner=Planner.ompl)

            if plan_result is None:
                self.get_logger().error("################### Moveit Planning Failed #################")
                continue

            break

        self.mover.execute(plan_result.trajectory) 

        step3_finish_time = self.get_clock().now()   

        """
        Step 4: Move upstraight
        """
        # Panning Loop
        while rclpy.ok():
            while rclpy.ok():
                image_right = self.get_latest_color("camera_right",
                                                    min_stamp=step3_finish_time)

                if image_right is None:
                    self.get_logger().error("No right camera image available.")
                    time.sleep(0.05)
                    continue

                result = self.dino.detect(image_right, "white cap")

                if len(result.boxes) == 0:
                    self.get_logger().warn("No bottle detected in right camera.")
                    cv2.imshow("Detection Result", image_right)
                    cv2.waitKey(10)
                    continue

                try:
                    annotated_image = self.dino.annotate(image_right, result, draw_mask=True)
                except Exception:
                    self.get_logger().warn("Bottle annotate failed, showing original image")
                    annotated_image = image_right

                cv2.imshow("Detection Result", annotated_image)
                cv2.waitKey(10)

                break

            mid_x = (result.boxes[0, 0] + result.boxes[0, 2]) / 2
            mid_y = (result.boxes[0, 1] + result.boxes[0, 3]) / 2

            self.get_logger().info(f"Mid pixel: ({mid_x}, {mid_y})")

            mid_coordinate = self.pixel_to_base_link("camera_right", mid_x, mid_y)

            if mid_coordinate is None:
                self.get_logger().error("Failed to compute 3D coordinate of bottle center.")
                continue

            self._publish_detection_marker(mid_coordinate)

            # 5cm up from bottle
            pose_grasp = Pose()
            pose_grasp.position.x = mid_coordinate[0]
            pose_grasp.position.y = mid_coordinate[1]
            pose_grasp.position.z = mid_coordinate[2] + 0.05
            pose_grasp.orientation.x = 0.9999992251396179
            pose_grasp.orientation.y = 3.387355945960735e-06
            pose_grasp.orientation.z = -0.0012208677362650633
            pose_grasp.orientation.w = 5.662425792252179e-06

            self.get_logger().info(f"############# Move to pose {pose_grasp} ###############")

            # move arm
            plan_result = self.mover.plan_pose('Arm2', pose_grasp, planner=Planner.pilz_lin)

            if plan_result is None:
                self.get_logger().error("################### Moveit Planning Failed #################")
                continue

            break

        self.mover.execute(plan_result.trajectory)

        self.gripper.close("right")

        """
        Step 5: Open cap — rotate Arm2 wrist counter-clockwise
        """

        # A gripper holding the cap may remain MOVING because it cannot reach
        # its mechanical CLOSED endpoint. Allow time to build grip force and
        # abort only on an explicit driver error.
        time.sleep(_CAP_GRIPPER_SETTLE_SEC)
        if self.gripper.read_status("right") == "ERROR":
            self.get_logger().error(
                "Right gripper reported ERROR; aborting cap opening"
            )
            return

        for turn in range(1, _CAP_TURN_COUNT + 1):
            self.get_logger().info(
                f"Opening cap: turn {turn}/{_CAP_TURN_COUNT}"
            )

            # Viewed from above the cap along the downward-facing gripper
            # axis, negative J2_6 rotation is counter-clockwise (verified on
            # the physical robot).
            if not self._rotate_cap_wrist(-_CAP_TURN_DEG, turn, "open"):
                return

            if turn == _CAP_TURN_COUNT:
                break

            # Release the cap before resetting the wrist, otherwise the
            # clockwise return motion would tighten the cap again.
            self.gripper.open("right")
            time.sleep(_CAP_GRIPPER_SETTLE_SEC)
            if self.gripper.read_status("right") == "ERROR":
                self.get_logger().error(
                    f"Right gripper ERROR after turn {turn} release"
                )
                return

            if not self._rotate_cap_wrist(_CAP_TURN_DEG, turn, "reset"):
                return

            self.gripper.close("right")
            time.sleep(_CAP_GRIPPER_SETTLE_SEC)
            if self.gripper.read_status("right") == "ERROR":
                self.get_logger().error(
                    f"Right gripper ERROR after turn {turn} re-grasp"
                )
                return

        # Keep holding the cap after the final turn and lift it vertically.
        pose_lift = self.mover.get_current_pose("Arm2")
        pose_lift.position.z += _CAP_LIFT_DISTANCE_M
        self.get_logger().info(
            f"Lifting opened cap by {_CAP_LIFT_DISTANCE_M:.3f} m"
        )
        plan_result = self.mover.plan_pose(
            "Arm2", pose_lift, planner=Planner.pilz_lin
        )
        if plan_result is None:
            self.get_logger().error("Opened-cap lift planning failed")
            return
        if not self.mover.execute(plan_result.trajectory):
            self.get_logger().error("Opened-cap lift execution failed")
            return

        self.get_logger().info("Cap opening and lift completed")

    def _rotate_cap_wrist(
        self,
        delta_deg: float,
        turn: int,
        phase: str,
    ) -> bool:
        """Plan and execute one low-speed relative J2_6 cap motion."""
        try:
            plan_result = self.mover.plan_joint_delta(
                "Arm2",
                "J2_6",
                math.radians(delta_deg),
                planner=Planner.pilz_cap_ptp,
            )
        except (ValueError, RuntimeError) as exc:
            self.get_logger().error(
                f"Cap turn {turn} {phase} target is invalid: {exc}"
            )
            return False

        if plan_result is None:
            self.get_logger().error(
                f"Cap turn {turn} {phase} planning failed"
            )
            return False
        if not self.mover.execute(plan_result.trajectory):
            self.get_logger().error(
                f"Cap turn {turn} {phase} execution failed"
            )
            return False
        return True

    # ------------------------------------------------------------------
    # 检测点 Marker 可视化
    # ------------------------------------------------------------------
    def _publish_detection_marker(
        self,
        coordinate: Tuple[float, float, float],
    ) -> None:
        """在 RViz 中发布一个红色小球 Marker 标出检测到的 3D 点。"""
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'detection'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = coordinate[0]
        marker.pose.position.y = coordinate[1]
        marker.pose.position.z = coordinate[2]
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.03
        marker.scale.y = 0.03
        marker.scale.z = 0.03
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime.sec = 0  # 0 = forever
        self._marker_pub.publish(marker)
        self.get_logger().info(
            f"Detection marker published at "
            f"({coordinate[0]:.4f}, {coordinate[1]:.4f}, {coordinate[2]:.4f})"
        )

    # ------------------------------------------------------------------
    # 彩色回调
    # ------------------------------------------------------------------
    def _color_callback(self, camera_name: str, msg: Image) -> None:
        """将彩色帧转为 BGR 并存入快照。"""
        try:
            color_bgr = self.ros_image_to_cv2(msg)
        except Exception as e:
            self.get_logger().error(
                f"[{camera_name}] color conversion failed: {e}",
                throttle_duration_sec=5.0,
            )
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self._snapshots_lock:
            snap = self._snapshots.setdefault(camera_name, {})
            snap['color'] = color_bgr
            snap['stamp_ns'] = stamp_ns

    # ------------------------------------------------------------------
    # 彩色查询 API
    # ------------------------------------------------------------------
    def get_latest_color(
        self,
        camera_name: str,
        min_stamp: Optional[rclpy.time.Time] = None,
    ) -> Optional[np.ndarray]:
        """返回最近一帧彩色图 (H×W×3 BGR uint8).

        Parameters
        ----------
        camera_name : str
            相机名.
        min_stamp : rclpy.time.Time or None
            若提供，则只返回时间戳晚于此值的帧，否则返回 None（用于等待新帧）。

        Returns
        -------
        np.ndarray or None
            无快照或帧过旧时返回 None.
        """
        with self._snapshots_lock:
            snap = self._snapshots.get(camera_name)
            if snap is None or 'color' not in snap:
                return None
            if min_stamp is not None:
                min_ns = min_stamp.nanoseconds
                if snap.get('stamp_ns', 0) < min_ns:
                    return None
            return snap['color']

    # ------------------------------------------------------------------
    # 深度回调
    # ------------------------------------------------------------------
    def _depth_callback(self, camera_name: str, msg: Image) -> None:
        """将对齐深度帧存入快照。"""
        try:
            depth = self._ros_depth_to_mm(msg)
        except Exception as e:
            self.get_logger().error(
                f"[{camera_name}] depth conversion failed: {e}",
                throttle_duration_sec=5.0,
            )
            return
        with self._snapshots_lock:
            snap = self._snapshots.setdefault(camera_name, {})
            snap['depth'] = depth

    # ------------------------------------------------------------------
    # 深度查询 API
    # ------------------------------------------------------------------
    def get_depth_at_pixel(
        self,
        camera_name: str,
        u: int,
        v: int,
        window: int = 1,
    ) -> Optional[float]:
        """查询指定像素位置的最新深度值 (物理尺度, 毫米).

        Parameters
        ----------
        camera_name : str
            相机名, 如 ``"camera_top"``, ``"camera_left"``, ``"camera_right"``.
        u, v : int
            像素坐标 (列, 行), 原点为图像左上角.
        window : int
            取该窗口内所有有效深度的中位数, 默认为 1 (即单像素).
            增大窗口可提高抗噪能力, 奇数.

        Returns
        -------
        float or None
            深度值 (mm), 如果无最新帧或无有效值则返回 None.
        """
        u = int(u)
        v = int(v)

        with self._snapshots_lock:
            snap = self._snapshots.get(camera_name)
            depth = snap.get('depth') if snap else None

        if depth is None:
            self.get_logger().warn(
                f"[{camera_name}] no depth frame available",
                throttle_duration_sec=2.0,
            )
            return None

        h, w = depth.shape
        half = window // 2

        # 边界裁剪
        r_min = max(0, v - half)
        r_max = min(h, v + half + 1)
        c_min = max(0, u - half)
        c_max = min(w, u + half + 1)

        patch = depth[r_min:r_max, c_min:c_max]
        valid = patch[patch > 0]  # 0 = 无效值

        if valid.size == 0:
            return None

        return float(np.median(valid))

    def get_latest_depth(self, camera_name: str) -> Optional[np.ndarray]:
        """返回最近一帧对齐深度图 (mm, uint16), 无最新帧返回 None."""
        with self._snapshots_lock:
            snap = self._snapshots.get(camera_name)
            return snap.get('depth') if snap else None

    # ------------------------------------------------------------------
    # 相机内参回调
    # ------------------------------------------------------------------
    def _camera_info_callback(self, camera_name: str, msg: CameraInfo) -> None:
        """存入 camera_info 快照 (用于 pixel→3D 反投影)."""
        with self._camera_info_lock:
            self._camera_infos[camera_name] = msg

    # ------------------------------------------------------------------
    # 像素 → base_link 3D 坐标转换
    # ------------------------------------------------------------------
    def pixel_to_base_link(
        self,
        camera_name: str,
        u: int,
        v: int,
        window: int = 1,
        timeout: float = 0.1,
    ) -> Optional[Tuple[float, float, float]]:
        """将深度图上的像素点转换为 ``base_link`` 下的 3D 坐标。

        流程:
          1. 从缓存的深度图中取像素 (u, v) 的深度 (mm)
          2. 用相机内参反投影到相机光学坐标系 (m)
          3. 通过 tf2 变换到 ``base_link``

        Parameters
        ----------
        camera_name : str
            ``"camera_top"`` / ``"camera_left"`` / ``"camera_right"``.
        u, v : int
            像素坐标 (列, 行).
        window : int
            深度查询的窗口大小, 见 ``get_depth_at_pixel``.
        timeout : float
            tf2 lookup 超时 (秒).

        Returns
        -------
        tuple (x, y, z) or None
            ``base_link`` 下的 3D 坐标 (m), 任一环节失败返回 None.
        """
        # ── 1. 获取深度 ──────────────────────────────────────
        depth_mm = self.get_depth_at_pixel(camera_name, u, v, window=window)
        if depth_mm is None:
            return None
        depth_m = depth_mm / 1000.0

        # ── 2. 获取相机内参 ──────────────────────────────────
        with self._camera_info_lock:
            info = self._camera_infos.get(camera_name)
        if info is None:
            self.get_logger().warn(
                f"[{camera_name}] no camera_info available",
                throttle_duration_sec=2.0,
            )
            return None

        # ── 3. 反投影: 像素 → 相机光学坐标 (右手系: X右 Y下 Z前) ──
        fx, fy = info.k[0], info.k[4]
        cx, cy = info.k[2], info.k[5]

        x_cam = (u - cx) / fx * depth_m
        y_cam = (v - cy) / fy * depth_m
        z_cam = depth_m

        # ── 4. tf2 变换到 base_link ──────────────────────────
        optical_frame = _CAMERA_OPTICAL_FRAMES.get(camera_name)
        if optical_frame is None:
            self.get_logger().error(
                f"[{camera_name}] unknown optical frame — "
                f"update _CAMERA_OPTICAL_FRAMES",
                throttle_duration_sec=10.0,
            )
            return None

        p_cam = PointStamped()
        p_cam.header.frame_id = optical_frame
        p_cam.header.stamp = self.get_clock().now().to_msg()
        p_cam.point.x = x_cam
        p_cam.point.y = y_cam
        p_cam.point.z = z_cam

        try:
            p_base = self._tf_buffer.transform(
                p_cam, "base_link",
                timeout=rclpy.duration.Duration(seconds=timeout),
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(
                f"[{camera_name}] tf lookup failed: {e}",
                throttle_duration_sec=2.0,
            )
            return None

        return (p_base.point.x, p_base.point.y, p_base.point.z)

    # ------------------------------------------------------------------
    # 图像转换工具
    # ------------------------------------------------------------------
    @staticmethod
    def _ros_depth_to_mm(msg: Image) -> np.ndarray:
        """将 ``sensor_msgs/Image`` (16UC1) 转为 uint16 深度图 (mm)。"""
        if msg.encoding not in _DEPTH_ENCODINGS:
            raise ValueError(
                f"Unsupported depth encoding: '{msg.encoding}', "
                f"expected one of {_DEPTH_ENCODINGS}"
            )
        expected_step = msg.width * 2
        if msg.step != expected_step:
            raise ValueError(
                f"Unexpected step={msg.step}, expected {expected_step}"
            )
        raw = np.frombuffer(msg.data, dtype=np.uint16)
        return raw.reshape((msg.height, msg.width))

    @staticmethod
    def ros_image_to_cv2(msg: Image) -> np.ndarray:
        """将 ``sensor_msgs/Image`` 转换为 OpenCV BGR 图像 (不依赖 cv_bridge)。

        支持 ``bgr8`` 和 ``rgb8`` 编码。

        Parameters
        ----------
        msg : Image
            ROS 图像消息

        Returns
        -------
        np.ndarray
            H×W×3 uint8 BGR 图像
        """
        if msg.encoding not in _COLOR_ENCODINGS:
            raise ValueError(
                f"Unsupported encoding: '{msg.encoding}', "
                f"expected one of {_COLOR_ENCODINGS}"
            )
        expected_step = msg.width * 3
        if msg.step != expected_step:
            raise ValueError(
                f"Unexpected step={msg.step}, expected {expected_step}"
            )

        raw = np.frombuffer(msg.data, dtype=np.uint8)
        frame = raw.reshape((msg.height, msg.width, 3))
        if msg.encoding == "rgb8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        return frame

    # ------------------------------------------------------------------
    # 位姿读取
    # ------------------------------------------------------------------
    def read_current_poses(self) -> Dict[str, Pose]:
        """读取双臂当前位姿, 返回 ``{"Arm1": Pose, "Arm2": Pose}``。"""
        poses: Dict[str, Pose] = {}
        for arm in ("Arm1", "Arm2"):
            try:
                pose = self.mover.get_current_pose(arm)
                p = pose.position
                q = pose.orientation
                self.get_logger().info(
                    f"[{arm}] current pose — "
                    f"pos: ({p.x:.4f}, {p.y:.4f}, {p.z:.4f}), "
                    f"ori: ({q.x:.4f}, {q.y:.4f}, {q.z:.4f}, {q.w:.4f})",
                )
                poses[arm] = pose
            except Exception as e:
                self.get_logger().error(f"[{arm}] failed to read pose: {e}")
                poses[arm] = Pose()
        return poses


def main():
    rclpy.init(args=sys.argv)

    node = XTrainerTask()

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()