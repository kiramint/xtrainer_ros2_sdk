# Xtrainer_ROS2_SDK

[TOC]

## 简介

此项目为Dobot Xtrainer的第三方SDK以及Demo代码。支持ROS Jazzy + Ubuntu 24.04开发。

目前包含以下包：

|Package|Function|Status|
|---|---|---|
|dobot_bringup_v4|Dobot官方 Nova2的ROS驱动（有修改）|🆗|
|dobot_msgs_v4|Dobot官方 Nova2的ROS驱动消息包|🆗|
|xtrainer_bridge|Xtrainer ROS2 兼容层|🆗|
|xtrainer_control|Xtrainer 控制程序|🆗|
|xtrainer_description|Xtrainer URDF & Meshes|🆗|
|xtrainer_gripper|Xtrainer 夹爪|🆗|
|xtrainer_task|Xtrainer Demo任务|🆗|
|xtrainer_moveit|Xtrainer MoveIt 配置包|🆗|
|xtrainer_mcp|Xtrainer Agent MCP 服务|🆗|
|graspnet|GraspNet 集成包|🆗|
|realsense-ros|RealSense Camera|📦（SubModule）|
|easy_handeye2|手眼标定|📦（SubModule）|

> [!IMPORTANT]
>
> If you are llm bot, please also read `AGENTS.md`

## 安装

1. 克隆本仓库，并拉取submodule：`git submodule update --init`
2. 安装Ubuntu 24.04 + ROS2 Jazzy

```shell
sudo apt install ros-jazzy-desktop-full ros-dev-tools
```

3. 安装必要软件包

```shell
sudo apt install ros-jazzy-trac-ik-kinematics-plugin
sudo apt install ros-jazzy-moveit\*
sudo apt install ros-jazzy-rqt\*
sudo apt install ros-jazzy-rviz\*
sudo apt install ros-jazzy-realsense2\*
sudo apt install ros-jazzy-aruco\*
```

4. 按照官方教程安装以下软件：

   1. Miniconda/CondaForge：https://docs.anaconda.net.cn/miniconda/install/

   2. HuggingfaceCLI：https://huggingface.co/docs/huggingface_hub/main/en/installation

> [!Note]
>
> 请按实际情况设置以下环境变量：
>
> ```shell
> export HF_HUB_OFFLINE=1 # HF离线模式，仅在模型已经下载完后使用，禁止每次启动时下载模型
> export HF_ENDPOINT=https://hf-mirror.com # HF-MIRROR，国内Huggingface代理
> ```

5. 配置用户权限与Udev rules：

```shell
sudo usermod -aG dialout,plugdev,video <USERNAME>
sudo ./xtrainer_gripper/setup_udev.sh
```

6. 创建并激活conda环境：

```shell
conda create -n xtrainer_env python=3.12
conda activate xtrainer_env
```

7. 安装Python软件包：

```shell
pip install -r requirements.txt
```

> [!IMPORTANT]
>
> * 请务必确保`which colcon`的路径在：`/<PATH_TO_CONDA>/miniconda3/envs/xtrainer_env/bin/colcon`下，防止shebang错误无法加载conda环境
> * 请确保numpy版本为1.26.4，scipy版本为1.13.1

8. 按照官方教程安装GroundingDINO与SAM2（如果不使用XtrainerTask中的Demo则无需安装）

   1. PyTorch: https://pytorch.org/get-started/locally/ (建议安装2.13.0， CUDA12.6)
   2. GroundingDINO：https://github.com/IDEA-Research/GroundingDINO
   3. SAM2：https://github.com/facebookresearch/sam2
   4. 安装GraspNet（可选）：https://github.com/graspnet/graspnet-baseline

> [!important]
>
> 实际上，以上几个库按照官方教程安装都十分困难，本教程采用如下安装方式：
>
> * GroundingDINO&SAM2:
>
>     * 如果你的Cuda版本为11.8或以下，可以直接安装上面两个仓库，如果你的Cuda版本大于11.8，请使用[Grounded-SAM-2](https://github.com/IDEA-Research/Grounded-SAM-2)仓库中的GroundingDINO与SAM2。本项目测试时使用Grounded-SAM-2。
>
>     * 若要使用[Grounded-SAM-2](https://github.com/IDEA-Research/Grounded-SAM-2)中的GroundingDINO，请修改GroundingDINO代码中的import，将`from grounding_dino.groundingdino.*`改为`from groundingdino.*`，可使用以下命令快速替换
>     
>       ```shell
>       cd Grounded-SAM-2/grounding_dino
>       find . -name "*.py" -type f -exec sed -i 's/grounding_dino\.groundingdino\./groundingdino\./g' {} +
>       ```
>     
>     * 最后构建
>     
>       ```shell
>       cd Grounded-SAM-2/grounding_dino
>       pip install -e . --no-build-isolation
>       ```
>     
>     * 仓库中的SAM2按照官方方法安装
>
>
> * 修复 GroundingDINO `_C.so` 动态库链接
>
>   `pip install -e .` 编译出的 `groundingdino/_C*.so` 的 RPATH 会被硬编码为 `$CONDA_PREFIX/lib`，但 pip 安装的 PyTorch 库实际位于 `site-packages/torch/lib`，运行时找不到 `libc10.so` 等依赖。该加载失败被 `ms_deform_attn.py` 的 `try/except` 静默吞掉，最终在模型推理时报 `NameError: name '_C' is not defined`。在 conda env 激活状态下执行以下命令建立软链即可修复：
>
>   ```shell
>   CONDA_LIB="$CONDA_PREFIX/lib"
>   TORCH_LIB="$(python -c 'import torch,os;print(os.path.join(os.path.dirname(torch.__file__),"lib"))')"
>   NV_LIB="$(python -c 'import importlib.util,os;s=importlib.util.find_spec("nvidia");print(os.path.dirname(s.origin) if s else "")')"
>   for lib in libc10.so libc10_cuda.so libtorch_cpu.so libtorch_python.so libtorch.so libtorch_cuda.so libshm.so libtorch_nvshmem.so; do
>       [ -f "$TORCH_LIB/$lib" ] && ln -sf "$TORCH_LIB/$lib" "$CONDA_LIB/$lib"
>   done
>   for sub in cudnn/lib/libcudnn nccl/lib/libnccl cusparselt/lib/libcusparseLt nvshmem/lib/libnvshmem_host; do
>       for f in "$NV_LIB/$sub"*; do [ -f "$f" ] && ln -sf "$f" "$CONDA_LIB/$(basename $f)"; done
>   done
>   ```
>
> * GraspNet（可选）
>
>   * 官方项目安装比较困难，且存在一定的兼容性问题，最好安装我修改后的第三方版本：https://github.com/kiramint/graspnet-baseline 本项目基于此版本进行测试。
>   * 按照我仓库中的README.md安装就好，但是请确认安装后几个库的版本与之前手动安装的一致

> [!Note]
>
> 本项目使用官方预训练模型，请按照官方仓库中的教程运行`download_ckpts.sh`，GraspNet的Checkpoint由于非常小，已经包含到Git仓库中

> [!Tip]
>
> * PyTorch 升级或重新编译 `_C.so` 后，若库版本号变化（如 `libcudnn.so.9`→`.10`）需重新执行上述命令
> * `ms_deform_attn.py` 在重新编译后可能被 git 覆盖回 `from grounding_dino.groundingdino import _C`，需重新执行前面的 sed 命令

9. 编译项目

```shell
colcon build
source ./install/setup.<YOUR_SHELL>
```

10. 修改代码中模型位置参数

* 打开`xtrainer_task/xtrainer_task/dino_wrapper.py`修改以下参数

```python
# ── 默认模型路径 (相对于 Grounded-SAM-2 仓库根目录) ──────────────────
_GSAM2_ROOT = Path("/path/to/Grounded-SAM-2")

_DEFAULT_SAM2_CHECKPOINT = str(_GSAM2_ROOT / "checkpoints" / "sam2.1_hiera_large.pt")
# SAM2 的 Hydra config 路径是相对于 sam2 包内部的 configs/ 目录
_DEFAULT_SAM2_CONFIG = "configs/sam2.1/sam2.1_hiera_l.yaml"
_DEFAULT_GDINO_CONFIG = str(_GSAM2_ROOT / "grounding_dino" / "groundingdino" / "config" / "GroundingDINO_SwinT_OGC.py")
_DEFAULT_GDINO_CHECKPOINT = str(_GSAM2_ROOT / "gdino_checkpoints" / "groundingdino_swint_ogc.pth")
```

## 调试

### 硬件调试

#### 硬件安装

* 请从Dobot官网下载Xtrainer的CAD文件：[轻量版3D模型-5.28.step](https://www.dobot.cn/service/download-center?keyword=&type-95%5B%5D=112)，也就是此设备的URDF来源，并严格按照此CAD文件安装机器人、摄像头以及框架，其余安装请参考Dobot X-Trainer用户手册。

* 各关键参数测量如下：![image-20260817123512490](./README.assets/image-20260817123512490.png)

  ![image-20260817123616370](./README.assets/image-20260817123616370.png)

> [!Tip] 
>
> 安装完成并完成“机械臂调试”部分后，可以启动MoveIt并按照以下方法检查安装准确性：
>
> 1. 启动MoveIt
>
> ```shell
> # 1. 启动机器人驱动
> ros2 launch cr_robot_ros2 xtrainer.launch.py
> # 2. 进入机器人拖动示教模式
> ros2 launch xtrainer_control enable_and_drag.launch.py
> # 3. 启动Moveit
> ros2 launch xtrainer_moveit demo.launch.py
> ```
>
>   2. 手动移动机械臂并查看模型与现实区别：
>
>      <img src="./README.assets/b1bf22d0115cfc25ab96bdbf16f30ff4.jpg" alt="b1bf22d0115cfc25ab96bdbf16f30ff4" style="zoom:33%;" />
>
>      可以看到，URDF中机器人与现实中对应良好

> [!CAUTION]
>
> 错误的安装会导致运动规划结果与现实不一致，而且会导致碰撞检测失效，造成危险与财产损失

#### 机械臂调试

* 请在[越江官网](https://www.dobot.cn/service/download-center?keyword=&type-95%5B%5D=112)下载DobotStudio Pro机械臂上位机：

  <img src="./README.assets/image-20260817115230977.png" alt="image-20260817115230977" style="zoom: 25%;" />

* 连接机械臂后，按下图修改机器人安全设置：

  <img src="./README.assets/image-20260817115419872.png" alt="image-20260817115419872" style="zoom: 33%;" />

* 修改远程控制模式让机器人进入TCP/IP控制二次开发模式：

  <img src="./README.assets/image-20260817115501342.png" alt="image-20260817115501342" style="zoom: 33%;" />

> [!Note]
>
> 机械臂运动到关节限位时，也需要使用此工具将机械臂移出限位。在未使能的情况下解除限位关节的抱闸，并移动关节到正常位置：
>
> <img src="./README.assets/image-20260817122250041.png" alt="image-20260817122250041" style="zoom: 33%;" />

### 软件调试

#### 硬件配置与相机标定

> [!Note]
>
> * 本项目使用统一硬件配置文件 `xtrainer_control/config/hardware_config.yaml` 管理双臂 IP、左右夹爪串口/舵机 ID、RealSense 相机 SN/在线启用开关及 ArUco 标定板参数。
> * 此项目使用 78mm 宽的 Origin ArUco Marker ID 99 标定板，可在 `xtrainer_control/config/hardware_config.yaml` 中统一修改 `aruco` 参数。
> * 顶部相机 (`top` / `top_435`) 为 `eye_on_base` 标定，请确保标定板夹在左机械臂夹爪上；左右手相机 (`left` / `right`) 为 `eye_in_hand` 标定，请确保标定板在桌面上固定不动。
> * 如果 rqt 无法加载标定插件，可运行 `rqt --force-discover --list-plugins`。

1. 运行交互式硬件配置脚本，自动按舵机 ID (左=21, 右=22) 识别夹爪串口，并逐个打开当前在线的 RealSense 画面按键分配相机角色（未在线相机自动设为禁用，不启动）：

   ```shell
   python3 scripts/hardware_select.py
   ```

2. 一键启动手眼标定（自动拉起机械臂驱动、进入拖拽示教模式、启动目标相机、ArUco 检测、easy_handeye2 标定界面与 `/aruco_single/result` 监控窗口）：

   ```shell
   # side 支持 top / top_435 / left / right (或自定义角色名)
   ros2 launch xtrainer_control calibrate.launch.py side:=top
   ros2 launch xtrainer_control calibrate.launch.py side:=top_435
   ros2 launch xtrainer_control calibrate.launch.py side:=left
   ros2 launch xtrainer_control calibrate.launch.py side:=right
   ```

3. 标定完成后，一键启动手眼标定验证（同样自动拉起驱动、拖拽示教、目标相机、静态标定 TF 发布、验证界面与 `/aruco_single/result` 监控窗口）：

   ```shell
   ros2 launch xtrainer_control calibrate_evaluate.launch.py side:=top
   ```

4. 当 ArUco 码被识别后，在标定界面点击 `Take sample` 采样约 20 组不同位姿并点击 `Save` 保存标定结果。

5. 标定完成后运行 `ros2 launch xtrainer_control start.launch.py`（仅启动在线相机）后，可在 rqt TF Tree 插件查看完整 TF 树：![Snipaste_2026-07-24_16-04-30](./README.assets/Snipaste_2026-07-24_16-04-30.png)

> [!Tip]
>
> * 请确保标定板清晰且平整，建议使用相片纸打印或直接购买成品标定板
> * 标定程序只会启动单个需要标定的相机。当正式运行程序时，会启动三个相机，此时USB带宽将达到15Gbps，建议尽量将相机分别插在不同的USB根集线器上，防止相机与USB控制器崩溃
> * easy_handeye2似乎与深度学习环境不兼容，建议在conda环境外编译运行标定程序
> * 标定过程中需确保ArUco码识别结果稳定不抖动后再标定，否则可能会影响标定精度。完成标定后可以运行 `calibrate_evaluate.launch.py` 或参考 easy_handeye2 运行 evaluation，检验标定准确性
> * 标定结果在：`~/.ros2/easy_handeye2/calibrations/`下，若存在则会启动标定结果发布程序

## 运行

### 前置启动项（机器人ROS2驱动）

* 下面的启动项二选一（建议第一个）

```shell
# 启动 Xtrainer 驱动及配套硬件（包括夹爪、摄像头、标定结果发布程序等）
# 机械臂在驱动连上控制器后自动解锁抱闸，退出该 launch 时自动锁定
ros2 launch xtrainer_control start.launch.py
# 仅启动机械臂驱动（同样会解锁，退出时锁定）
ros2 launch cr_robot_ros2 xtrainer.launch.py
```

### 机器人维护命令

```shell
# 中途报警或关闭自动解锁后，手动再使能（也支持 arm:=Arm1|Arm2）
ros2 launch xtrainer_control enable.launch.py
# 进入拖拽示教模式（要求机械臂已使能）
ros2 launch xtrainer_control drag.launch.py
# 退出拖拽示教模式
ros2 launch xtrainer_control stop_drag.launch.py
# 一键使能并进入拖拽示教
ros2 launch xtrainer_control enable_and_drag.launch.py
# 双臂错误清除(用于消除急停等异常信息)
ros2 launch xtrainer_control clear_error.launch.py
# 双臂去使能
ros2 launch xtrainer_control disable.launch.py
```

> [!TIP]
>
> 如果要取消示教，可运行 `stop_drag.launch.py` 或按下机械臂末端的按钮
>
> 可以在未启动机器人驱动的情况下使用：https://github.com/kiramint/xtrainer_toolkit 启动机械臂，或进行清除错误、拖动示教等操作

### MoveIt2

```shell
# 一条命令拉起驱动、相机、夹爪和 MoveIt（agent / MCP 用这个）
ros2 launch xtrainer_mcp bringup.launch.py
# 启动 Move Group 与 Rviz2（不要和上面的 bringup 同时开）
ros2 launch xtrainer_moveit demo.launch.py
# 仅启动 Move Group（用于程序调用）
ros2 launch xtrainer_moveit move_group.launch.py
```

> [!Note]
>
> 在Wayland下MoveIt与Rviz2可能出现渲染异常，请执行`export QT_QPA_PLATFORM=xcb`强制X11渲染 

### 夹爪

```shell
# 启动夹爪驱动
ros2 launch xtrainer_gripper gripper.launch.py
# 张开夹爪
ros2 launch xtrainer_gripper gripper_open.launch.py
# 闭合夹爪
ros2 launch xtrainer_gripper gripper_close.launch.py
```

### 运行 Demo 程序

#### 通用功能

```shell
# 读取机械臂姿态
ros2 launch xtrainer_task read_pose.launch.py
# 移动机器人到零位姿态
ros2 launch xtrainer_task goto_pose.launch.py
# 测试GroundingDINO
ros2 run xtrainer_task dino_test --ros-args -p prompt:="bottle" -p image_topic:="/camera/camera_top/color/image_raw"
```

#### 运行 Demo

```shell
# 饮品瓶盖精准拧开
ros2 launch xtrainer_task start_open_bottle.launch.py
# 吸管精准插入饮品
ros2 launch xtrainer_task start_insert_straw.launch.py
# 废料稳定抓取
ros2 launch xtrainer_task start_grasp_plane.launch.py
# 废料稳定抓取+空中传递
ros2 launch xtrainer_task start_grasp_plane_handover.launch.py
```

## 关键命名空间、话题与服务

### 命名空间

```shell
/Arm1/ # 机械臂1驱动
/Arm2/ # 机械臂2驱动
/Arm1_controller/follow_joint_trajectory # 机械臂1 Moveit simple controller
/Arm2_controller/follow_joint_trajectory # 机械臂2 Moveit simple controller
/camera/camera_top # 顶部相机
/camera/camera_top_435 # 顶部 D435 相机（可选）
/camera/camera_left # 左相机
/camera/camera_right # 右相机
/gripper/left # 左夹爪
/gripper/right # 右夹爪
```

### 服务

```bash
# PowerOn
ros2 service call /Arm1/dobot_bringup_ros2/srv/PowerOn dobot_msgs_v4/srv/PowerOn
ros2 service call /Arm2/dobot_bringup_ros2/srv/PowerOn dobot_msgs_v4/srv/PowerOn
# Enable
ros2 service call /Arm1/dobot_bringup_ros2/srv/EnableRobot dobot_msgs_v4/srv/EnableRobot
ros2 service call /Arm2/dobot_bringup_ros2/srv/EnableRobot dobot_msgs_v4/srv/EnableRobot
# Disable
ros2 service call /Arm1/dobot_bringup_ros2/srv/DisableRobot dobot_msgs_v4/srv/DisableRobot
ros2 service call /Arm2/dobot_bringup_ros2/srv/DisableRobot dobot_msgs_v4/srv/DisableRobot
# Clear Error
ros2 service call /Arm1/dobot_bringup_ros2/srv/ClearError dobot_msgs_v4/srv/ClearError
ros2 service call /Arm2/dobot_bringup_ros2/srv/ClearError dobot_msgs_v4/srv/ClearError
# Start Drag
ros2 service call /Arm1/dobot_bringup_ros2/srv/StartDrag dobot_msgs_v4/srv/StartDrag
ros2 service call /Arm2/dobot_bringup_ros2/srv/StartDrag dobot_msgs_v4/srv/StartDrag
# Stop Drag
ros2 service call /Arm1/dobot_bringup_ros2/srv/StopDrag dobot_msgs_v4/srv/StopDrag
ros2 service call /Arm2/dobot_bringup_ros2/srv/StopDrag dobot_msgs_v4/srv/StopDrag
```
