"""xtrainer_control 离线单元测试: 硬件配置读写 + RobotController 状态机与 Executor 防死锁。"""

import threading
import time

import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from dobot_msgs_v4.srv import (
    BrakeControl,
    ClearError,
    DisableRobot,
    EnableRobot,
    PowerOn,
    RobotMode,
    StartDrag,
    StopDrag,
)
from xtrainer_control.hardware_config import (
    build_realsense_launch_args,
    load_hardware_config,
    make_default_camera_config,
    save_hardware_config,
)
from xtrainer_control.robot_control import (
    ROBOT_MODE_DISABLED,
    ROBOT_MODE_DRAG,
    ROBOT_MODE_ERROR,
    ROBOT_MODE_IDLE,
    ROBOT_MODE_NO_POWER,
    RobotController,
    has_active_executor,
)


def test_hardware_config_roundtrip(tmp_path):
    cfg_file = tmp_path / "hardware_config.yaml"
    cfg = load_hardware_config(cfg_file)
    assert cfg["grippers"]["left"]["servo_id"] == 21
    assert cfg["grippers"]["right"]["servo_id"] == 22
    assert cfg["arms"]["Arm1"]["ip_address"] == "192.168.5.1"

    cfg["cameras"]["front"] = make_default_camera_config(
        "front", serial_no="999900001111", model="D435i", enabled=True
    )
    cfg["cameras"]["left"]["enabled"] = False
    save_hardware_config(cfg, cfg_file)

    reloaded = load_hardware_config(cfg_file)
    assert reloaded["cameras"]["front"]["camera_name"] == "camera_front"
    assert reloaded["cameras"]["front"]["serial_no"] == "999900001111"
    assert reloaded["cameras"]["front"]["enabled"] is True
    assert reloaded["cameras"]["left"]["enabled"] is False

    rs_args = build_realsense_launch_args(reloaded["cameras"]["front"])
    assert rs_args["serial_no"] == "'999900001111'"
    assert rs_args["camera_name"] == "camera_front"
    assert rs_args["pointcloud.enable"] == "false"
    assert rs_args["rgb_camera.color_profile"] == "1280x720x15"


class _MockDobotArmServer(Node):
    """在进程内模拟双臂 Dobot Dashboard 服务状态机。"""

    def __init__(self):
        super().__init__("mock_dobot_server")
        self.modes = {"Arm1": ROBOT_MODE_NO_POWER, "Arm2": ROBOT_MODE_DISABLED}
        self.latch_error = {"Arm1": False, "Arm2": False}
        self.calls = []

        for ns in ("Arm1", "Arm2"):
            prefix = f"/{ns}/dobot_bringup_ros2/srv"
            self.create_service(
                RobotMode,
                f"{prefix}/RobotMode",
                lambda req, res, a=ns: self._on_robot_mode(a, req, res),
            )
            self.create_service(
                PowerOn,
                f"{prefix}/PowerOn",
                lambda req, res, a=ns: self._on_power_on(a, req, res),
            )
            self.create_service(
                EnableRobot,
                f"{prefix}/EnableRobot",
                lambda req, res, a=ns: self._on_enable(a, req, res),
            )
            self.create_service(
                DisableRobot,
                f"{prefix}/DisableRobot",
                lambda req, res, a=ns: self._on_disable(a, req, res),
            )
            self.create_service(
                ClearError,
                f"{prefix}/ClearError",
                lambda req, res, a=ns: self._on_clear_error(a, req, res),
            )
            self.create_service(
                StartDrag,
                f"{prefix}/StartDrag",
                lambda req, res, a=ns: self._on_start_drag(a, req, res),
            )
            self.create_service(
                StopDrag,
                f"{prefix}/StopDrag",
                lambda req, res, a=ns: self._on_stop_drag(a, req, res),
            )
            self.create_service(
                BrakeControl,
                f"{prefix}/BrakeControl",
                lambda req, res, a=ns: self._on_brake(a, req, res),
            )

    def _on_robot_mode(self, arm, _req, res):
        res.res = 0
        res.robot_return = f"{{{self.modes[arm]}}}"
        return res

    def _on_power_on(self, arm, _req, res):
        self.calls.append((arm, "PowerOn"))
        if self.modes[arm] == ROBOT_MODE_NO_POWER:
            self.modes[arm] = ROBOT_MODE_DISABLED
        res.res = 0
        return res

    def _on_enable(self, arm, _req, res):
        self.calls.append((arm, "EnableRobot"))
        if self.modes[arm] == ROBOT_MODE_DISABLED:
            self.modes[arm] = ROBOT_MODE_IDLE
            res.res = 0
        else:
            res.res = -1
        return res

    def _on_disable(self, arm, _req, res):
        self.calls.append((arm, "DisableRobot"))
        if self.modes[arm] == ROBOT_MODE_DRAG:
            res.res = -1
        else:
            self.modes[arm] = ROBOT_MODE_DISABLED
            res.res = 0
        return res

    def _on_clear_error(self, arm, _req, res):
        self.calls.append((arm, "ClearError"))
        if not self.latch_error[arm] and self.modes[arm] == ROBOT_MODE_ERROR:
            self.modes[arm] = ROBOT_MODE_DISABLED
        res.res = 0
        return res

    def _on_start_drag(self, arm, _req, res):
        self.calls.append((arm, "StartDrag"))
        if self.modes[arm] in (ROBOT_MODE_IDLE, ROBOT_MODE_DRAG):
            self.modes[arm] = ROBOT_MODE_DRAG
            res.res = 0
        else:
            res.res = -1
        return res

    def _on_stop_drag(self, arm, _req, res):
        self.calls.append((arm, "StopDrag"))
        if self.modes[arm] == ROBOT_MODE_DRAG:
            self.modes[arm] = ROBOT_MODE_IDLE
        res.res = 0
        return res

    def _on_brake(self, arm, _req, res):
        self.calls.append((arm, "BrakeControl"))
        res.res = 0
        return res


@pytest.fixture(scope="module")
def mock_server():
    rclpy.init()
    srv = _MockDobotArmServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(srv)
    t = threading.Thread(target=executor.spin, daemon=True)
    t.start()
    time.sleep(0.1)
    yield srv
    executor.shutdown()
    t.join(timeout=2.0)
    srv.destroy_node()
    rclpy.try_shutdown()


def test_robot_controller_without_external_executor_no_deadlock(mock_server):
    """验证 ROS2 Jazzy 下无外部 Executor 连续多次调用不会因 global_executor 残留死锁。"""
    mock_server.modes["Arm1"] = ROBOT_MODE_NO_POWER
    mock_server.modes["Arm2"] = ROBOT_MODE_DISABLED
    mock_server.latch_error["Arm1"] = False
    mock_server.latch_error["Arm2"] = False

    client_node = Node("test_cli_no_exec")
    try:
        # 故意先触发一次 spin_once，制造 Jazzy node.executor 残留场景
        rclpy.spin_once(client_node, timeout_sec=0.01)
        assert client_node.executor is not None
        assert has_active_executor(client_node) is False

        ctrl = RobotController(client_node)
        assert ctrl.enable_all(["Arm1", "Arm2"], timeout=10.0) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_IDLE
        assert mock_server.modes["Arm2"] == ROBOT_MODE_IDLE

        assert ctrl.start_drag_all(["Arm1", "Arm2"], timeout=5.0) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_DRAG
        assert mock_server.modes["Arm2"] == ROBOT_MODE_DRAG

        # 拖拽状态下调 enable_arm(exit_drag=True) 应自动 StopDrag 退回 IDLE
        assert ctrl.enable_arm("Arm1", timeout=5.0, exit_drag=True) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_IDLE

        # 拖拽状态下调 disable_arm 应先 StopDrag 再 DisableRobot
        assert ctrl.disable_arm("Arm2", timeout=5.0) is True
        assert mock_server.modes["Arm2"] == ROBOT_MODE_DISABLED

        # 模拟可清除报警与锁死报警
        mock_server.modes["Arm1"] = ROBOT_MODE_ERROR
        mock_server.latch_error["Arm1"] = False
        assert ctrl.clear_error_arm("Arm1", timeout=5.0) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_DISABLED

        mock_server.modes["Arm2"] = ROBOT_MODE_ERROR
        mock_server.latch_error["Arm2"] = True
        assert ctrl.clear_error_arm("Arm2", timeout=2.0) is False
    finally:
        client_node.destroy_node()


def test_robot_controller_with_multithreaded_executor(mock_server):
    """验证节点挂载在 MultiThreadedExecutor 上时服务调用正常且不重复挂载 global executor。"""
    mock_server.modes["Arm1"] = ROBOT_MODE_DISABLED
    mock_server.latch_error["Arm1"] = False

    client_node = Node("test_cli_mt_exec")
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(client_node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    try:
        assert has_active_executor(client_node) is True
        ctrl = RobotController(client_node)
        assert ctrl.enable_arm("Arm1", timeout=5.0) is True
        assert ctrl.start_drag("Arm1", timeout=5.0) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_DRAG
        assert ctrl.stop_drag("Arm1", timeout=5.0) is True
        assert mock_server.modes["Arm1"] == ROBOT_MODE_IDLE
    finally:
        ex.shutdown()
        t.join(timeout=2.0)
        client_node.destroy_node()
