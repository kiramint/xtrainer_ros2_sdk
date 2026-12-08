# XTrainer ROS2 SDK 修复与重构 Walkthrough

## 修改总览

### 1. Bug 1 修复 & 新增 `drag` / `stop_drag` (`xtrainer_control`, `xtrainer_mcp`)
- **修复 ROS 2 Jazzy `node.executor` 残留死锁**：在 [robot_control.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/xtrainer_control/robot_control.py) 中新增 `has_active_executor(node)`（排除 `global_executor` 且校验 `node in ex.get_nodes()`），同步更新 [node.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_mcp/xtrainer_mcp/node.py) 的 `wait_future`；超时自动调用 `remove_pending_request` 清理残留请求。
- **补全状态校验与统一生命周期**：
  - `enable_arm(..., exit_drag=True)` 在拖拽态（mode 6）自动先执行 `StopDrag` 退回正常伺服空闲态（mode 5）；
  - `start_drag` / `stop_drag` / `clear_error_arm` 均校验控制器返回码 `res == 0` 并轮询确认 `RobotMode` 实际切换；
  - 抽取 `run_cli_action` 统一为所有短生命周期控制脚本挂载后台 `SingleThreadedExecutor`，彻底移除了旧脚本在 `Node.__init__` 内直接阻塞和 `sys.exit` 的缺陷。
- **新增拖拽控制入口**：
  - 新增 [drag_arms.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/xtrainer_control/drag_arms.py)、[stop_drag_arms.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/xtrainer_control/stop_drag_arms.py) 及 [drag.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/launch/drag.launch.py)、[stop_drag.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/launch/stop_drag.launch.py)；
  - 全部控制 launch（`enable` / `disable` / `drag` / `stop_drag` / `enable_and_drag` / `clear_error`）均支持 `arm:=both|Arm1|Arm2`。

---

### 2. Bug 2 修复 & 夹爪按舵机 ID 动态匹配 (`xtrainer_gripper`)
- **修复 `gripper_open.launch.py` / `gripper_close.launch.py` 偶发无反应**：
  - [gripper_control.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_gripper/xtrainer_gripper/gripper_control.py) 修正 `_has_active_executor()` 并覆盖 `_spin_a_bit` / `wait_position` / `wait_status` / `spin_once`，新增 `flush()`（调用 `Publisher.wait_for_all_acked` 确保 DDS 确认送达）；
  - [gripper_open_arms.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_gripper/xtrainer_gripper/gripper_open_arms.py) 与 [gripper_close_arms.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_gripper/xtrainer_gripper/gripper_close_arms.py) 改用后台 `SingleThreadedExecutor` + `flush()` 后安全销毁，launch 新增 `side:=both|left|right` 与 `wait:=false|true`。
- **串口调换自动识别与多线程隔离**：
  - [gripper_node.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_gripper/xtrainer_gripper/gripper_node.py) 新增 `resolve_gripper_ports()`，启动时按舵机 ID（默认左=21、右=22）核验并自动扫描重绑串口，单侧离线平滑降级 `OFFLINE` 不崩溃，主循环升级为 `MultiThreadedExecutor` + 回调组隔离，默认参数来自统一硬件配置。

---

### 3. Bug 3 修复：TF 树延迟与相机延迟 (`dobot_bringup_v4`, `xtrainer_control`, `xtrainer_moveit`, `xtrainer_task`)
- **驱动二进制实时流防截断与重连解耦**：
  - [tcp_socket.h](file:///opt/Project/xtrainer_ros2_sdk/dobot_bringup_v4/include/dobot_bringup/tcp_socket.h) / [tcp_socket.cpp](file:///opt/Project/xtrainer_ros2_sdk/dobot_bringup_v4/src/tcp_socket.cpp) 拆分 `tcpRecvExact`（专供 30004 端口 1440B 二进制流，不再因 `0x3B ';'` 提前截断失步）与 `tcpRecvUntil`（专供 29999 端口 ASCII 指令）；
  - [command.cpp](file:///opt/Project/xtrainer_ros2_sdk/dobot_bringup_v4/src/command.cpp) 遇到 `local_data.len != 1440` 时立刻断开重连恢复边界对齐，并将重连改为非阻塞冷却时间避免 `sleep(3)` 阻塞实时反馈；
  - [cr_robot_ros2.cpp](file:///opt/Project/xtrainer_ros2_sdk/dobot_bringup_v4/src/cr_robot_ros2.cpp) 在无 `FeedInfo` 订阅者时跳过每臂 100Hz 的 JSON 序列化。
- **TF 提频与重复 RSP 防护**：
  - [xtrainer.launch.py](file:///opt/Project/xtrainer_ros2_sdk/dobot_bringup_v4/launch/xtrainer.launch.py) 读取统一硬件配置，并将 `robot_state_publisher` 的 `publish_frequency` 显式设为 `50.0` Hz（解除 Jazzy 默认 20Hz 节流）；
  - [demo.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_moveit/launch/demo.launch.py) 新增 `use_rsp`（默认 `false`），防止重复启动第二个 RSP 与驱动 `/tf` 冲突。
- **按需启动在线相机与 QoS 对齐**：
  - [start.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/launch/start.launch.py) 仅启动 `enabled=true` 且当前 USB 在线的 RealSense 相机及对应点云节点，并统一应用 `1280x720x15` 避免 USB/DDS 带宽饱和与离线相机轮询卡顿；
  - [start_open_bottle.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_task/xtrainer_task/start_open_bottle.py)、[start_insert_straw.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_task/xtrainer_task/start_insert_straw.py)、[detect_desk_object.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_task/xtrainer_task/detect_desk_object.py)、[graspnet_sam_test.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_task/xtrainer_task/graspnet_sam_test.py)、[graspnet_sam_region_test.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_task/xtrainer_task/graspnet_sam_region_test.py) 统一升级为 `BEST_EFFORT + KEEP_LAST(1)` 图像/点云订阅 QoS 与 120s TF 缓存。

---

### 4. 统一硬件配置、硬件选择脚本与一键手眼标定
- 新增统一配置 [hardware_config.yaml](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/config/hardware_config.yaml) 与配置/探测工具 [hardware_config.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/xtrainer_control/hardware_config.py)。
- 新增交互式硬件配置脚本 [hardware_select.py](file:///opt/Project/xtrainer_ros2_sdk/scripts/hardware_select.py)（并在 [requirements.txt](file:///opt/Project/xtrainer_ros2_sdk/requirements.txt) 补充 `pyserial` 与 `pyrealsense2`）：
  - 自动按舵机 ID 扫描识别左右夹爪串口及 `/dev/serial/by-id`；
  - 依次打开在线 RealSense 摄像头预览画面（`pyrealsense2` 优先，无该包时自动回退至临时 `realsense2_camera_node`），窗口按键选择 `1:top / 2:top_435 / 3:left / 4:right / 5:自定义 / 0:跳过`，未在线相机自动禁用。
- 合并原 4 个手眼标定文件为统一的 [calibrate.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/launch/calibrate.launch.py)，重构 [calibrate_evaluate.launch.py](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/launch/calibrate_evaluate.launch.py)（同步修复 `image_is_rectified: False`），均通过 `side:=top|top_435|left|right` 一键拉起驱动、自动拖拽示教、相机、ArUco、标定/验证界面及 `/aruco_single/result` 的 `rqt_image_view`。
- 同步更新 [README.md](file:///opt/Project/xtrainer_ros2_sdk/README.md)、[xtrainer_control/README.md](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_control/README.md)、[xtrainer_gripper/README.md](file:///opt/Project/xtrainer_ros2_sdk/xtrainer_gripper/README.md) 与 [AGENTS.md](file:///opt/Project/xtrainer_ros2_sdk/AGENTS.md)。

---

## 离线验证结果

| 验证项 | 执行命令 / 范围 | 结果 |
|---|---|---|
| 全量编译 | `./colcon_build.sh`（清理 `xtrainer_control` 与 `xtrainer_gripper` 旧产物后编译全部 15 个包，含 C++ `cr_robot_ros2`） | **通过**（15/15 packages finished, 1m40s） |
| 机械臂控制 & 硬件配置单测 | `pytest xtrainer_control/test/test_robot_and_config.py -v`（配置读写、Mock 双臂服务在无 Executor / MultiThreadedExecutor 下的连续使能/拖拽/退拖拽/清错验证） | **3/3 PASSED** |
| 夹爪按 ID 寻址 & 送达单测 | `pytest xtrainer_gripper/test/test_gripper_offline.py -v`（模拟左右串口调换自动重绑、单侧离线容错、10 次短生命周期开合指令可靠送达） | **3/3 PASSED** |
| MCP 既有回归测试 | `pytest xtrainer_mcp/test/test_geometry.py -v` | **7/7 PASSED** |
| 全量 Launch 展开校验 | `start.launch.py`、`calibrate.launch.py` (`top`/`top_435`/`left`/`right`)、`calibrate_evaluate.launch.py` (`top`/`top_435`/`left`/`right`)、6 个臂控 launch、3 个夹爪 launch、`xtrainer.launch.py`、`xtrainer_moveit/demo.launch.py` | **20/20 PASSED** |
| 硬件向导干跑演练 | `python3 scripts/hardware_select.py --dry-run --no-gui`（实测通过 `rs-enumerate-devices -s` 探测到本机在线 D435I SN `346122072230` 并完成跳过与汇总输出） | **通过** |
