# xtrainer_control — XTrainer 控制程序

XTrainer 双臂机器人系统的顶层控制包，负责统一硬件配置管理、整机启动、机械臂状态控制与一键手眼标定/验证。

## 统一硬件配置

所有双臂 IP、左右夹爪串口/舵机 ID、RealSense 相机 SN/在线开关及 ArUco/手眼标定参数统一保存在：

```text
xtrainer_control/config/hardware_config.yaml
```

可通过根目录交互式脚本自动探测并写入配置：

```bash
python3 scripts/hardware_select.py
```

- 自动按舵机 ID（默认左=21、右=22）识别左右夹爪串口并记录 `/dev/serial/by-id`
- 依次打开在线 RealSense 画面按键选择角色（`top` / `top_435` / `left` / `right` / 自定义 / 跳过），未在线或跳过的相机置为 `enabled: false` 不再启动

## Launch 文件

| 文件 | 说明 |
|------|------|
| `start.launch.py` | **主启动**：双臂驱动 + 夹爪 + 仅启动已启用且当前在线的相机/点云 + 标定 TF 发布 |
| `enable.launch.py` | 一键使能机械臂（支持 `arm:=both\|Arm1\|Arm2`，拖拽态下自动退出拖拽） |
| `disable.launch.py` | 一键去使能机械臂（支持 `arm:=both\|Arm1\|Arm2`） |
| `drag.launch.py` | 一键进入拖拽示教模式（支持 `arm:=both\|Arm1\|Arm2`） |
| `stop_drag.launch.py` | 一键退出拖拽示教模式（支持 `arm:=both\|Arm1\|Arm2`） |
| `enable_and_drag.launch.py` | 一键使能 + 拖拽示教（支持 `arm:=both\|Arm1\|Arm2`） |
| `clear_error.launch.py` | 清除报警并校验模式脱离报警/碰撞态（支持 `arm:=both\|Arm1\|Arm2`） |
| `calibrate.launch.py` | **统一一键手眼标定**（`side:=top\|top_435\|left\|right`，自动拉起驱动、拖拽示教、相机、ArUco 与 `rqt_image_view`） |
| `calibrate_evaluate.launch.py` | **统一一键标定验证**（`side:=top\|top_435\|left\|right`，自动拉起驱动、拖拽示教、相机、标定 TF 发布、验证界面与 `rqt_image_view`） |

## Entry Points

| 命令 | 功能 | 对应 launch |
|------|------|-------------|
| `enable_arms` | 按 RobotMode 状态机使能并确认退出拖拽态 | `enable.launch.py` |
| `disable_arms` | 双臂去使能（拖拽态先自动 StopDrag） | `disable.launch.py` |
| `drag_arms` | 开启拖拽示教并校验进入模式 6 | `drag.launch.py` |
| `stop_drag_arms` | 关闭拖拽示教并校验退出模式 6 | `stop_drag.launch.py` |
| `enable_and_drag` | 双臂使能 + 拖拽示教 | `enable_and_drag.launch.py` |
| `clear_error` | 清除报警并校验脱离模式 9/11 | `clear_error.launch.py` |

## 一键手眼标定与验证

```bash
# 手眼标定 (默认自动启动机械臂驱动、切入拖拽模式并打开 /aruco_single/result 监控窗口)
ros2 launch xtrainer_control calibrate.launch.py side:=top
ros2 launch xtrainer_control calibrate.launch.py side:=top_435
ros2 launch xtrainer_control calibrate.launch.py side:=left
ros2 launch xtrainer_control calibrate.launch.py side:=right

# 标定验证
ros2 launch xtrainer_control calibrate_evaluate.launch.py side:=top

# 若机械臂驱动已在其他终端运行，可关闭重复拉起:
ros2 launch xtrainer_control calibrate.launch.py side:=top start_driver:=false auto_drag:=false
```

标定产物路径：`~/.ros2/easy_handeye2/calibrations/<name>.calib`

## 编译

```bash
./colcon_build.sh --packages-select xtrainer_control
source install/setup.bash
```
