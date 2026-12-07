# WebApp 日常推理标准流程

## 日常唯一入口

以后只修改：

```text
deployment/config/robot_deploy.yaml
```

然后从控制机执行：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/robot_deploy.sh start
```

这一条命令会完成：

1. 生成 server/client 运行配置；
2. 从控制机建立 SSH 隧道；
3. 在 GPU 主机启动 policy server；
4. 启动本地 drivers/cameras/grippers/MoveIt/bridge；
5. 启动 WebApp；
6. 打印 WebApp 地址。

启动后在浏览器进入 **Inference -> Launch -> Run**。

停止：

```bash
./deployment/scripts/robot_deploy.sh stop
```

查看状态：

```bash
./deployment/scripts/robot_deploy.sh status
```

只校验配置，不启动硬件：

```bash
./deployment/scripts/robot_deploy.sh check
```

### 配置文件关键字段

```yaml
interface: joint          # joint 或 ee

model:
  checkpoint: /Data/.../pretrained_model
  deployment: nero-drag-joint16-rtc
  device: cuda:1
  server_template: deployment/config/server_nero_drag_joint16_rtc.yaml
  inference_mode: rtc_trained
  task: pick up the bottle and place it in the white box

control:
  driver_speed_percent: 60
  joint_velocity_limits: 0.8,0.8,0.8,0.8,0.8,0.8,0.8
  joint_acceleration_limits: 1.5,1.5,1.5,1.5,1.5,1.5,1.5
  reference_velocity_limits: 0.8,0.8,0.8,0.8,0.8,0.8,0.8
  reference_acceleration_limits: 1.5,1.5,1.5,1.5,1.5,1.5,1.5
  reference_jerk_limits: 60,60,60,60,60,60,60
  max_joint_step_rad: 0.027
  reset_duration_s: 8.0
  reset_settle_timeout_s: 60.0

gripper:
  backend: canfd          # canfd / socketcan / rs485
  right_present: true
  left_present: false
```

`interface: joint` 使用现有 `joint16` 接口；`interface: ee` 使用
`rot6d20` TCP 位姿接口和 `xtac_umi_g1` 策略类型。两种接口共用同一个
`robot_deploy.sh start` 和 WebApp 流程。

切到 EE checkpoint 时，只需把配置改成类似：

```yaml
interface: ee
model:
  checkpoint: /Data/.../ee_checkpoint/pretrained_model
  deployment: nero-bimanual-pi05
  server_template: deployment/config/server_nero_pi05.yaml
  inference_mode: chunk
  task: pick up the object
```

joint 和 ee 的相机 key、语义、reset 方式和 policy robot type 由
`prepare_robot_deploy.py` 自动选择，不需要再改启动命令。

以下内容保留为底层命令和排障参考。

以后固定使用三条主命令：GPU policy server、本地机器人栈、WebApp 推理。
本地一键启动会自动拉起 WebApp，命令行 rollout 只保留作排障入口。

> 安全：每次启动前确认工作区无人、机械臂有支撑、急停可用。停止本地驱动会让
> 机械臂释放力矩。

## 1. GPU 主机：启动 policy server

在控制机打开一个常驻终端：

```bash
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
  -L 7447:127.0.0.1:7447 zhiyuan@10.10.6.11 \
  'cd /home/zhiyuan/nero_duo_arm && exec ./deployment/scripts/joint16_start_server.sh'
```

保持终端运行，等待：

```text
Deployment warmed: name=nero-drag-joint16-rtc
Policy server ready: deployment=nero-drag-joint16-rtc
```

确认本地端口：

```bash
ss -ltn | grep '127.0.0.1:7447'
```

## 2. 控制机：一键启动本地和 WebApp

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/joint16_restart_local.sh
```

输入 `START` 后，脚本会启动（默认驱动速度 `speed_percent=40`）：

```text
0 = drivers
1 = cameras
2 = grippers
3 = moveit
4 = bridge
5 = webapp
```

并自动检查：

- 左右臂 CAN；
- 右侧 ZQWL CAN FD；
- 右夹爪反馈；
- 三路相机；
- MoveIt `/move_action`；
- bridge socket；
- WebApp `http://<控制机IP>:8080` 健康检查。

启动完成后打开：

```text
http://10.10.10.46:8080
```

如果机械臂不在训练 home，先在 WebApp 点击 **Training Home**，确认到位后再启动
推理。

## 3. WebApp：执行推理

进入左侧 **Inference** 面板：

1. 点击 **Launch**。
2. 等待状态从 `loading` 变为 `idle`。
3. 确认日志出现：
   - `Captured initial robot position (16 keys)`
   - `Using configured robot reset position (16 keys)`
4. 确认工作区安全后点击 **Run**。
5. 异常或结束时点击 **Stop**。

WebApp 当前默认使用（OP3 实际量程 0.12 m，训练夹爪开度范围 0.0365--0.09 m）：

```text
rollout: /home/work/nero_duo_arm/deployment/scripts/joint16_run_nero_drag_rollout.sh
task:    pick up the bottle and place it in the white box
```

Launch 前 preflight 会检查：

- rollout 脚本存在且可执行；
- bridge socket 存在；
- 本地 `127.0.0.1:7447` 正在监听；
- bridge schema 为 `joint16`；
- bridge 没有锁存 motion fault；
- 右夹爪驱动和反馈健康。

如果显示 `bridge fault is latched`，在 inference 已停止时点击
**Clear bridge fault**，再重新 Launch。

默认 reset 返回插值为 8 秒，之后最多等待 60 秒收敛。需要更慢的 reset 时，在启动
本地栈的 shell 中设置：

```bash
JOINT16_RESET_DURATION_SEC=12 \
JOINT16_RESET_SETTLE_TIMEOUT_SEC=90 \
./deployment/scripts/joint16_restart_local.sh
```

## 停止

1. WebApp 点击 **Stop**。
2. 需要回训练 home 时点击 **Training Home**，或执行：
   ```bash
   cd /home/work/nero_duo_arm
   ./deployment/scripts/joint16_move_home.sh
   ```
3. 关闭本地栈：
   ```bash
   tmux kill-session -t joint16
   ```
4. GPU server 终端按 `Ctrl-C`，SSH 隧道会同时关闭。

## 只检查不启动

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/joint16_restart_local.sh --check
```

预期最后输出：

```text
CHECK OK: CAN interfaces and gripper adapter are ready.
```

## 运行中夹爪报 CAN-FD I/O error

如果 WebApp 日志出现：

```text
CAN-FD send failed: [Errno 5] Input/output error
```

先检查适配器是否仍被系统枚举：

```bash
lsusb | grep -i '3562\|zqwl\|ucan'
ls -l /dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00
```

任一命令找不到设备，说明 USB 适配器已经掉线。处理顺序：

1. 重新插拔右侧 ZQWL，优先直连主板后置 USB，不经过 Hub/延长线；
2. 使用短的带屏蔽 USB 数据线，并远离电机动力线和 CAN 线；
3. 重新插好后必须重启本地栈，不能只点 **Clear bridge fault**：
   ```bash
   ./deployment/scripts/joint16_restart_local.sh
   ```
4. 如果机械臂运动时反复掉线，更换 USB 线或考虑带供电的 USB Hub。

当前默认夹爪参数：

```text
驱动速度: JOINT16_DRIVER_SPEED_PERCENT=40
物理夹爪量程: JOINT16_GRIPPER_MAX_M=0.12
reset 插值: 8 s
reset 收敛等待: 60 s
```

推理循环本身若显示约 `30 Hz`、单步 work 约 `10 ms`，则慢速主要来自机械臂驱动/参考速度限制，
不是 policy server 推理。

## ZQWL 每次运行后必须重新插拔

这不是夹爪电机故障，而是 ZQWL USB-CDC 适配器/串口链路失联或挂死。现场日志中可看到：

```text
usb ... USB disconnect
cdc_acm ... usb_submit_urb(write bulk) failed: -19
```

以及 USB 仍枚举但 CAN 完全无回包：

```text
/dev/ttyACM1 存在
gripper.sh right status -> no read-only position response
```

VLA 部署默认已关闭指尖传感器 1000 Hz 高频轮询，因为夹爪指尖数据不参与当前策略：

```text
JOINT16_GRIPPER_TACTILE_ENABLED=false
```

如确实需要指尖数据，可显式打开，但建议先降低到 100 Hz 验证稳定性：

```bash
JOINT16_GRIPPER_TACTILE_ENABLED=true \
JOINT16_GRIPPER_TACTILE_RATE=100 \
./deployment/scripts/joint16_restart_local.sh
```

还需要现场排除：

- USB 线/接口松动，优先直连后置 USB；
- 运动时线缆拉扯，使用短线并固定；
- 电机动力线/24 V 线与 USB 线并行造成干扰；
- CAN_H/CAN_L、终端电阻和共地；
- 若仍反复出现，优先改用稳定的 SocketCAN 适配器，而不是 USB-CDC 适配器。

## 使用 ZLG 替代 ZQWL

ZLG 只有在 Linux 下能被识别为 SocketCAN 接口时才可直接使用。先确认：

```bash
lsusb
ip -details link show can0
ip -details link show can1
```

如果 ZLG 适配器暴露了 `can1`，启动时使用：

```bash
cd /home/work/nero_duo_arm
JOINT16_GRIPPER_BACKEND=socketcan \
JOINT16_LEFT_GRIPPER_PRESENT=false \
JOINT16_RIGHT_GRIPPER_CAN_INTERFACE=can1 \
./deployment/scripts/joint16_restart_local.sh
```

脚本会自动执行：

```bash
sudo ./deployment/scripts/enable_canfd.sh can1 1000000 5000000
```

直接只读验证：

```bash
./deployment/scripts/gripper.sh right status \
  --transport socketcan --interface can1
```

如果 `ip link` 里没有 `can0/can1`，而只有厂商 `libusbcanfd.so`/`zlgcan` API，
当前 ROS 夹爪节点不能直接使用该 ZLG 适配器，需要先安装能生成 SocketCAN 接口的
Linux 驱动，或新增 `zlgcan` transport 后端。
