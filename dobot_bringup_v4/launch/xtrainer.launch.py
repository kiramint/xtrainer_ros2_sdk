"""双臂同时启动 (优先从统一硬件配置 hardware_config.yaml 读取双臂参数，回退至 param.json)。"""

import json
import os

import launch_ros.actions
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def _load_arm_configs():
    cur_path = os.path.split(os.path.realpath(__file__))[0] + "/"
    cur_json_path = os.path.join(cur_path + "../config", "param.json")
    with open(cur_json_path, "r", encoding="utf-8") as f:
        json_data = json.load(f)
    node_info = json_data["node_info"]

    arm1 = dict(node_info[0])
    arm2 = dict(node_info[1])
    arm1.setdefault("publish_rate", 50.0)
    arm1.setdefault("auto_enable", True)
    arm1.setdefault("auto_enable_timeout", 60.0)
    arm2.setdefault("publish_rate", 50.0)
    arm2.setdefault("auto_enable", True)
    arm2.setdefault("auto_enable_timeout", 60.0)
    rsp_freq = 50.0

    try:
        from xtrainer_control.hardware_config import load_hardware_config

        cfg = load_hardware_config()
        arms_cfg = cfg.get("arms", {})
        if isinstance(arms_cfg.get("Arm1"), dict):
            arm1.update(arms_cfg["Arm1"])
        if isinstance(arms_cfg.get("Arm2"), dict):
            arm2.update(arms_cfg["Arm2"])
        rsp_cfg = cfg.get("robot_state_publisher", {})
        if isinstance(rsp_cfg, dict) and "publish_frequency" in rsp_cfg:
            rsp_freq = float(rsp_cfg["publish_frequency"])
    except Exception:
        pass

    arm1["ip_address"] = os.getenv("ARM1_IP", str(arm1["ip_address"]))
    arm2["ip_address"] = os.getenv("ARM2_IP", str(arm2["ip_address"]))
    return arm1, arm2, rsp_freq


def _load_robot_description():
    xtrainer_description_pkg = get_package_share_directory("xtrainer_description")
    urdf_path = os.path.join(xtrainer_description_pkg, "urdf", "x_trainer.urdf")
    if urdf_path.endswith(".urdf"):
        with open(urdf_path, "r", encoding="utf-8") as f:
            return f.read()
    return xacro.process_file(urdf_path).toxml()


def generate_launch_description():
    arm1_info, arm2_info, rsp_freq = _load_arm_configs()
    robot_description = _load_robot_description()

    auto_enable_arg = DeclareLaunchArgument(
        "auto_enable",
        default_value="true" if bool(arm1_info.get("auto_enable", True)) else "false",
        description="驱动连上控制器后是否自动解锁抱闸 (true | false)",
    )
    auto_enable_val = ParameterValue(LaunchConfiguration("auto_enable"), value_type=bool)

    # ── robot_state_publisher: 显式设为 50Hz，避免 Jazzy 默认 20Hz 节流导致 /tf 延迟 ──
    rsp_node = launch_ros.actions.Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "frame_prefix": "",
            "ignore_timestamp": False,
            "publish_frequency": float(rsp_freq),
        }],
    )

    # 左臂节点 — namespace Arm1
    arm1_node = launch_ros.actions.Node(
        package="cr_robot_ros2",
        executable="cr_robot_ros2_node",
        name=arm1_info["robot_node_name"],
        namespace="Arm1",
        output="screen",
        parameters=[{
            "robot_ip_address": arm1_info["ip_address"],
            "robot_type": arm1_info["robot_type"],
            "trajectory_duration": float(arm1_info["trajectory_duration"]),
            "robot_node_name": arm1_info["robot_node_name"],
            "joint_names": list(arm1_info["joint_names"]),
            "JointStatePublishRate": float(arm1_info.get("publish_rate", 50.0)),
            "auto_enable": auto_enable_val,
            "auto_enable_timeout": float(arm1_info.get("auto_enable_timeout", 60.0)),
        }],
    )

    # 右臂节点 — namespace Arm2
    arm2_node = launch_ros.actions.Node(
        package="cr_robot_ros2",
        executable="cr_robot_ros2_node",
        name=arm2_info["robot_node_name"],
        namespace="Arm2",
        output="screen",
        parameters=[{
            "robot_ip_address": arm2_info["ip_address"],
            "robot_type": arm2_info["robot_type"],
            "trajectory_duration": float(arm2_info["trajectory_duration"]),
            "robot_node_name": arm2_info["robot_node_name"],
            "joint_names": list(arm2_info["joint_names"]),
            "JointStatePublishRate": float(arm2_info.get("publish_rate", 50.0)),
            "auto_enable": auto_enable_val,
            "auto_enable_timeout": float(arm2_info.get("auto_enable_timeout", 60.0)),
        }],
    )

    # joint_states 合并节点 (事件驱动合并双臂)
    joint_states_node = launch_ros.actions.Node(
        package="xtrainer_bridge",
        executable="xtrainer_joint_states",
        name="xtrainer_joint_states",
        output="screen",
        parameters=[{
            "arm1_joint_names": list(arm1_info["joint_names"]),
            "arm2_joint_names": list(arm2_info["joint_names"]),
            "arm1_joint_state_topic": "/Arm1/joint_states_robot",
            "arm2_joint_state_topic": "/Arm2/joint_states_robot",
        }],
    )

    # controller 节点 (FollowJointTrajectory -> ServoJ)
    controller_node = launch_ros.actions.Node(
        package="xtrainer_bridge",
        executable="xtrainer_controller",
        name="xtrainer_controller",
        output="screen",
        parameters=[{
            "arm1_servoj_service": "/Arm1/dobot_bringup_ros2/srv/ServoJ",
            "arm2_servoj_service": "/Arm2/dobot_bringup_ros2/srv/ServoJ",
        }],
    )

    return LaunchDescription([
        auto_enable_arg,
        rsp_node,
        arm1_node,
        arm2_node,
        joint_states_node,
        controller_node,
    ])
