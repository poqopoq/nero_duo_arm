# Dual NERO 部署

工作区：`/home/work/nero_duo_arm`。本目录包含部署文档、配置和验收脚本。

## 文档

- [硬件与系统基线](docs/00_hardware_baseline.md) — CAN/相机固定映射、坐标参数
- [驱动、CAN 与软件急停](docs/01_driver_can_safety.md) — namespace、反馈检查、急停
- [相机接入与标定](docs/02_sensors_and_calibration.md) — 三路 RealSense、外参标定
- [MoveIt 与标准支撑位](docs/03_moveit_and_park.md) — 规划、轨迹桥、Park/复位
- [UMI 数据到 LeRobot](docs/04_umi_lerobot.md) — zarr/HDF5 转换、训练数据
- [VLA 链路](docs/05_vla_pipeline.md) — 单臂/双臂 bridge、policy server、client
- [Web 控制台](docs/11_stage8_webapp.md) — 启动、安全顺序、相机
- [使用手册与命令速查](docs/12_usage_and_commands.md) — 日常命令入口
- [OmniPicker 3 与 CAN FD](docs/17_omnipicker3_canfd.md) — 官方协议、ZQWL/SocketCAN、ROS 2 接口
- [旧 CTAG2F90-D 夹爪记录](docs/17_gripper_can_diagnostics.md) — 迁移前硬件资料
- [夹爪指尖传感器](docs/18_gripper_ft_sensor.md) — CAN FD 双面读数、旧 UART/RS485 兼容
- [Xense 双臂训练](docs/19_xense_bimanual_training.md) — 数据与训练流程
- [RoboTwin joint16 真机部署](docs/20_robotwin_joint16_real.md) — 16-D 关节 checkpoint、server/client 和验收顺序
- [远端 ACT 首次运行](docs/21_remote_act_first_run.md) — 远端 GPU 和策略服务
- [拖动示教到 LeRobot](docs/22_drag_teach_lerobot.md) — freedrive、直接录制、增广和训练
- [执行层参考平滑与安全限速](docs/23_execution_smoothing.md) — 150 Hz reference shaper、时间戳丢弃、跟踪误差降速和 IK continuity
- [WebApp 日常推理标准流程](docs/24_webapp_inference_workflow.md) — server、本地栈、WebApp Launch/Run 三步法
- [自适应指尖力夹取](docs/25_adaptive_grasp.md) — 两指力控、HOLD 判定、目标力调整和滑移保护
- [抓取流程与任务切换](docs/26_pick_flow.md) — `current`/`paper_tube` 参数档、服务器 SAM2、状态机、力记录和释放
- [项目交接](PROJECT_HANDOFF.md) — 当前状态、映射、快速复验

## 控制机统一启动

修改 `config/robot_deploy.yaml` 后，从控制机一条命令启动 GPU policy server、
本地机器人栈和 WebApp：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/robot_deploy.sh start
```

`interface: joint` 使用 `joint16`，`interface: ee` 使用 `rot6d20`。速度通过
`control.driver_speed_percent` 配置。停止和状态：

```bash
./deployment/scripts/robot_deploy.sh stop
./deployment/scripts/robot_deploy.sh status
```

## 抓取任务快速入口

抓取任务默认使用服务器上的 SAM2.1 tiny。先启动远程服务：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_sam.sh start
curl -s http://127.0.0.1:8765/health
```

启动纸筒任务：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  side:=right dry_run:=true enable_motion:=false
```

启动通用任务或临时调整目标力：

```bash
./deployment/scripts/task_switch.sh current \
  side:=right dry_run:=true enable_motion:=false

./deployment/scripts/task_switch.sh paper_tube \
  --target-force 0.25 \
  side:=right dry_run:=true enable_motion:=false
```

切换参数档前必须停止已有流程并确认机械臂、夹爪静止。完整说明见
`docs/26_pick_flow.md`。

## 快速检查

```bash
cd /home/work/nero_duo_arm/deployment
./scripts/check_stage0.sh
./scripts/check_realsense.sh
sudo ./scripts/enable_can.sh can_left 1000000
sudo ./scripts/enable_can.sh can_right 1000000
./scripts/check_nero_feedback.sh can_left
./scripts/check_nero_feedback.sh can_right
```

驱动和 MoveIt 都启动后，校验驱动 `tcp_pose` 与 MoveIt `*_tcp_link` 是否一致：

```bash
/usr/bin/python3 ./scripts/check_tcp_contract.py
```

脚本只读，不安装软件、不修改网络、不启动运动。真机运动前先读
`docs/12_usage_and_commands.md` 的安全边界。
