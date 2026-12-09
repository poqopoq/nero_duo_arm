# Dual NERO 项目交接

> 更新：2026-11-23
>
> 环境：原生 Ubuntu 22.04.5 + ROS 2 Humble
> 工作区：`/home/work/nero_duo_arm`

## 1. 项目结构

```text
/home/work/nero_duo_arm/
├── ros2_ws/src/
│   ├── agx_arm_ros/              # AgileX 官方 NERO 驱动
│   ├── dual_nero_description/
│   ├── dual_nero_cameras/
│   ├── dual_nero_control/
│   ├── dual_nero_moveit_config/
│   ├── dual_nero_calibration/
│   └── dual_nero_webapp/
├── dependencies/pyAgxArm/        # 官方 Python SDK
└── deployment/                   # 文档、配置、验收脚本
```

## 2. 固定映射

```text
左 NERO CAN: 004500404648571620303731 -> can_left, 1 Mbit/s
右 NERO CAN: 002200384648570B20303731 -> can_right, 1 Mbit/s
固件:        v121 / 1.21

左腕 D405: 260522270991
右腕 D405: 261122272091
D435:      263422075415
```

机械坐标：

```text
world: 桌面平面、两基座中心中点，+X 指向桌内，+Y 指向左
left base:  xyz=[0, +0.30, 0], yaw=pi
right base: xyz=[0, -0.30, 0], yaw=pi
基座中心距: 0.60 m
TCP: tool0 沿工具轴 +0.245 m（68 mm 组合连接件 + 177 mm OP3 安装面到中心）
```

## 3. 当前状态

已通过：

- 左右 CAN 稳定命名、1 Mbit/s 通信、7 关节反馈。
- 左右 namespace 隔离、单臂/双臂软件急停、14 电机失能。
- 双臂 MoveIt 规划、碰撞检查、轨迹桥 dry-run、单臂/双臂真机低速执行。
- 真实轨迹取消联锁、稳定 park pose 复位与失能验证。
- 三路 Color `640×480@30` 短测和 Web app 端到端接口。
- 旧 CTAG 夹爪只读反馈、真实开合、MoveIt `GripperCommand` 小幅往返。
- 旧 CTAG 夹爪空载 10×10 位置/速度 `200/200`、低速软件急停 `4/4`。
- 默认 ROS 2 夹爪入口已切换为 OmniPicker 3 CAN FD；官方控制帧、1M/5M
  BRS、只读位置查询、ZQWL/SocketCAN 后端和 ROS 兼容接口已实现。
- 官网当前 `OP3_P0_URDF_EC` URDF/网格已集成，MoveIt 主关节为
  `*_op3_joint1`（0..0.02 m）；厂商未提供闭环 mimic，12 个旋转关节作为
  被动关节保留。默认 TCP 使用 0.245 m 当前估计，真实耦合仍须现场验证。
- 单臂/双臂 VLA bridge 的 dry-run、IK 干跑和假 action server 测试。
- 相机外参求解的合成数据测试：固定相机与 eye-in-hand 均通过。
- 夹爪实物 TCP 枢轴标定工具、开度拟合工具及其单元测试。
- 自适应抓取与抓取流程已拆分为 `current`/`paper_tube` 两套参数档，共用预抓取位、
  接触/HOLD 判定、5 Hz 检测、70 mm 深度门限和服务器 SAM2；目标力支持
  `target_force_n`/`--target-force` 启动时显式覆盖。
- 远程 SAM2.1 tiny 已在 `zhiyuan@10.10.6.11` 的 RTX 4090 CUDA 环境完成健康检查。

仍未验收：

- OmniPicker 3 真机只读反馈、真实开合、ID 冲突、CAN FD 掉线和急停边界。
- 带载抓取、真实堵塞清障、长时热稳定、夹爪 CAN 掉线恢复。
- 夹爪实物 TCP 标定、D435 USB3 下正式 10 分钟稳定性。
- Web/MoveIt 全链路真机联锁、真实 SmolVLA checkpoint 整链路。
- 真实物理急停。

## 3.1 标定入口

相机外参：

```bash
ros2 launch dual_nero_calibration capture.launch.py camera:=right_wrist samples:=20
ros2 run dual_nero_calibration solve_extrinsics \
  --camera right_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<timestamp> \
  --strict
```

夹爪实物 TCP（脚本只读 TF，不控制机械臂）：

```bash
ros2 run dual_nero_calibration calibrate_gripper_tcp \
  --side right --samples 12 --strict
```

夹爪开度（卡尺读数，至少两组）：

```bash
ros2 run dual_nero_calibration calibrate_gripper_opening \
  --side right --measurement 0=OPENING_MM --measurement 500=OPENING_MM
```

详细安全和验收步骤见 `docs/02_sensors_and_calibration.md` 与
`docs/17_gripper_can_diagnostics.md` 第 11、12 节（旧 CTAG 工具）；更换 OmniPicker 3 后须按 `docs/17_omnipicker3_canfd.md` 重新标定。标定结果只是数据，必须人工
同步驱动 `tcp_offset` 和 URDF `*_tcp_x/y/z` 后才进入 MoveIt/VLA 链路。

## 4. 安全状态

- `deployment/config/support_pose.yaml` 只保存 MoveIt Park 使用的全限位内目标；
  夹爪安装后的物理停止位允许在失能时超限，上电由 `recover_joint_limits.sh`
  自动清故障、使能并收回限位。恢复不修改运行时 `speed_percent`，而是以
  `50 Hz` 发布每步不超过 `0.0015 rad` 的平滑位置序列；常驻 `--watch` 还会在
  每次电机 `失能 -> 使能` 后重新检查。`joint2` 下限 `-1.760` 是唯一保留的
  放宽项。
- `joint4` 上限 `2.14`，`joint6` 范围 `[-0.7330383, 0.8726646]`。
- 软件急停：`/left/emergency_stop`、`/right/emergency_stop` 加两侧
  `control_enable=false`；没有物理急停。
- 失能前必须确认机械臂有支撑、关节误差在阈值内、硬件超限标志为 false。

## 5. 原生 Ubuntu 快速复验

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/install_native_dependencies.sh
sudo ./deployment/scripts/install_can_stable_names.sh
./deployment/scripts/install_realsense_udev.sh

cd ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

cd /home/work/nero_duo_arm/deployment
sudo ./scripts/enable_can.sh can_left 1000000
sudo ./scripts/enable_can.sh can_right 1000000
./scripts/check_nero_feedback.sh can_left
./scripts/check_nero_feedback.sh can_right
./scripts/check_realsense.sh
```

MoveIt 只读检查：

```bash
ros2 launch dual_nero_moveit_config moveit_planning.launch.py gui:=false rviz:=false
python3 deployment/scripts/test_dual_moveit_plan.py
python3 deployment/scripts/test_dual_collision.py
```

## 6. 文档索引

```text
docs/00_hardware_baseline.md          硬件、CAN、相机、坐标
docs/01_driver_can_safety.md          驱动、namespace、软件急停
docs/02_sensors_and_calibration.md    相机接入与标定
docs/03_moveit_and_park.md            MoveIt、轨迹桥、支撑位
docs/04_umi_lerobot.md                UMI 转 LeRobot、训练数据
docs/05_vla_pipeline.md               单臂/双臂 VLA 链路
docs/11_stage8_webapp.md              Web 控制台
docs/12_usage_and_commands.md         使用手册与命令速查
docs/17_omnipicker3_canfd.md         OmniPicker 3 CAN FD、ROS 2 接口与验收
docs/17_gripper_can_diagnostics.md   旧 CTAG 夹爪协议与验收
docs/18_gripper_ft_sensor.md         指尖六轴力传感器
docs/19_xense_bimanual_training.md   双臂数据训练
docs/20_robotwin_joint16_real.md     RoboTwin joint16 真机部署
docs/21_remote_act_first_run.md      远端 ACT 首次运行
docs/22_drag_teach_lerobot.md        拖动示教与数据录制
docs/23_execution_smoothing.md       执行平滑与安全限速
docs/24_webapp_inference_workflow.md WebApp 推理标准流程
docs/25_adaptive_grasp.md            自适应指尖力夹取
docs/26_pick_flow.md                 抓取流程、任务切换与服务器 SAM2
```
