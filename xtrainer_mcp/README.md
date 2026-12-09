# xtrainer_mcp

给 Agent 用的 XTrainer 控制与感知接口。这个包不启动硬件，也不在进程里放一份 MoveIt；它订阅已经在跑的 ROS 2 图，规划、逆解和自碰撞都交给 `move_group`。

先拉起机器人和 MoveIt，再由 Agent 另开进程启动 MCP。MCP 走 stdio，stdout 只能给协议，所以不能放进 `ros2 launch`。

## 启动底层 ROS 图

```bash
# 驱动、在线相机、夹爪、手眼 TF、move_group、RViz
ros2 launch xtrainer_mcp bringup.launch.py

# 不要 RViz
ros2 launch xtrainer_mcp bringup.launch.py use_rviz:=false
```

抱闸仍由 `cr_robot_ros2_node` 负责：连上控制器后解锁，进程退出时锁定。

不要同时再跑会下发轨迹的 `xtrainer_task` 脚本（执行器只能有 `move_group` 这一份）。

## Agent 自动发现与手动配置

仓库已内置跨机器便携的工作区自动发现配置，**无需硬编码绝对路径**：

- **启动脚本**：`scripts/run_xtrainer_mcp.sh`（自动定位仓库根目录、隔离 Conda、缺少 `.vendor` 时自动装入 `mcp` SDK、严格保护 stdio `stdout` 纯净）
- **Antigravity**：`.agents/plugins/xtrainer/`（自动注册 `xtrainer` MCP Server）+ `.agents/skills.json`（自动挂载 `xtrainer_mcp/skills/robot-manipulate/SKILL.md`）
- **Claude Code / 通用 MCP 客户端**：仓库根目录 `.mcp.json`

若需手动在全局配置（如 `~/.gemini/config/mcp_config.json`）注册：

```json
{
  "mcpServers": {
    "xtrainer": {
      "command": "/opt/Project/xtrainer_ros2_sdk/scripts/run_xtrainer_mcp.sh"
    }
  }
}
```

### 手动预装 `.vendor`（可选，首次运行启动脚本也会自动安装）

```bash
/usr/bin/python3 -m pip install \
  --target /opt/Project/xtrainer_ros2_sdk/xtrainer_mcp/.vendor \
  --break-system-packages 'mcp>=1.2,<3'
```

### CLI 兜底调用（未挂载原生 MCP 工具时）

在不支持工作区自动发现、或刚写入配置尚未重启会话的 Agent 环境中，可直接通过同一脚本执行单步或多步调用：

```bash
# 查看所有工具及签名
./scripts/run_xtrainer_mcp.sh --list-tools

# 单步调用
./scripts/run_xtrainer_mcp.sh --call get_status
./scripts/run_xtrainer_mcp.sh --call gripper_open '{"side":"left","speed":1.0}'

# 多步串联 (共享同一进程缓存的 plan_id)
./scripts/run_xtrainer_mcp.sh --batch '[
  {"tool":"plan_named","args":{"arm":"Arm1","name":"Home1"}},
  {"tool":"check_plan","args":{"plan_id":"$last_plan_id"}},
  {"tool":"execute_plan","args":{"plan_id":"$last_plan_id"}}
]'
```

## 话题和服务

支持相机：`camera_top`、`camera_top_435`、`camera_left`、`camera_right`（以及 `xtrainer_control/config/hardware_config.yaml` 中配置的自定义相机）。

| 名字 | 作用 |
| --- | --- |
| `/joint_states` | 12 个驱动关节，弧度 |
| `/camera/<name>/color/image_raw` | 彩色图 |
| `/camera/<name>/aligned_depth_to_color/image_raw` | 对齐深度，uint16 毫米 |
| `/camera/<name>/color/camera_info` | 内参 K |
| `/tf`、`/tf_static` | 手眼标定和机器人模型 |
| `/display_planned_path` | 规划结果，RViz 能看到 |
| `/plan_kinematic_path` | 只规划 |
| `/execute_trajectory` | 执行缓存的完整轨迹 |
| `/compute_fk`、`/compute_ik` | 正逆运动学 |
| `/check_state_validity` | 整机自碰撞，不含点云 |
| `/Arm1_controller/follow_joint_trajectory`、`/Arm2_controller/follow_joint_trajectory` | move_group 实际下发的动作 |
| `/ArmX/dobot_bringup_ros2/srv/ServoJ` | 直接关节伺服，接口里用弧度，发出去是度 |
| `/gripper/left/*`、`/gripper/right/*` | 夹爪 |
| `/ArmX/dobot_bringup_ros2/srv/{EnableRobot,DisableRobot,ClearError,StartDrag,StopDrag,RobotMode}` | 抱闸、拖拽与报警 |

深度光学坐标系是 `camera_<name>_color_optical_frame`。位姿默认在 `base_link`。关节对外都是弧度。

## 工具清单（共 25 个）

| 工具 | 作用 |
| --- | --- |
| `get_camera_frame` | 最新彩色 JPEG 和 16 位深度 PNG。没有画面立刻报错 |
| `project_pixel` | 像素 → 光学坐标 → `base_link`。深度用窗口中值，变换用该帧时间戳 |
| `transform_optical_point` | 光学坐标系里的点，用最新 TF 变到 `base_link` |
| `get_tcp_pose` | TCP 或 tip 的世界位姿 |
| `get_status` | 双臂模式、关节、TCP、夹爪、已缓存的计划号 |
| `plan_joints` / `plan_pose` / `plan_named` | 只规划。JSON 超过 200 点会抽稀，并写明原始点数 |
| `execute_plan` | 执行完整轨迹。起点差超过 0.05 rad、自碰撞或正在动时拒绝 |
| `check_self_collision` / `check_joints` / `check_plan` | 整机自碰撞和接触点 |
| `fk` / `ik` | 优先走 move_group。FK 服务不在时用同一份 URDF |
| `servo_joints` | 最多 60 点，dt 0.02–0.5 秒，单步 ≤ 0.15 rad，总时长 ≤ 5 秒 |
| `gripper_open` / `gripper_close` / `gripper_set_torque` / `gripper_get_state` | 夹爪。力矩 0–1000，发送后自动 `flush` 确认送达 |
| `clear_error` / `unlock_brakes` / `lock_brakes` / `start_drag` / `stop_drag` / `get_robot_mode` | 报警、抱闸与拖拽示教 |

`arm` 取 `Arm1` 或 `Arm2`。抱闸、拖拽和报警还可以取 `both`。夹爪 `side` 取 `left`、`right` 或 `both`。`link` 取 `tcp`（默认，`L1_gripper_tcp` / `L2_gripper_tcp`）或 `tip`。

规划器：`ompl`（RRTConnect）、`pilz_ptp`、`pilz_lin`。速度比例 0.3，加速度比例 0.1。

执行、ServoJ、夹爪、抱闸与拖拽同一时间只能有一个。读状态、规划、FK、IK 和碰撞检查可以并行。`execute_plan` 会一直等到结束。

命名姿态来自 SRDF：`Home1` 属于 Arm1，`Home2` 属于 Arm2，都是各关节 0。
