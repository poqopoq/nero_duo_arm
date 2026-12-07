# OmniPicker 3 夹爪与 CAN FD

> 当前默认驱动为 AGILINK OmniPicker 3 (OP3)。CAN 协议依据 AGIBOT
> [OmniPicker 产品手册](https://www.agibot.com/DOCS/OS/omnipicker-manual)
> 第 6.3 节，并参考
> [AgibotTech/agilink_omnihand_sdk](https://github.com/AgibotTech/agilink_omnihand_sdk)
> 的 OP3 ROS 2 文档。当前 URDF/网格来自 AGILINK [Technical Documents](https://www.agilink-ai.com/omni-picker3tdf/24.html)
> 中的 `OP3_P0_URDF_EC` 包。旧版 CTAG2F90-D 驱动仍保留为
> `ctag_left_gripper_node` / `ctag_right_gripper_node`。


> **2026-12-02 更新**:现场夹爪和两片指尖传感器已切回 **CAN FD**。
> CAN FD 夹爪控制使用官方 29 位寄存器写 `0x13/sub 0x01`；指尖传感器使用
> 扩展帧读取寄存器 `0x06`。旧简化标准帧仅保留给经典 CAN/RS485 兼容路径。
> RS485 驱动保留作兼容/诊断用途，但不再是现场默认链路。

官方模型文件已经复制到 `dual_nero_description/meshes/omnipicker3/`，来源记录
见 `meshes/omnipicker3/SOURCE.md`。

## 1. 硬件与 CAN FD 参数

- 固件必须支持 CAN，官网要求 CAN 协议固件不低于 `3.3.0`。
- OP3 默认通信模式是 CAN/CAN-FD；使用版本 30 的 DIP 开关时，引脚 3、4
  打开，其余关闭。
- CAN FD 仲裁域：`1 Mbps`，采样点 `80%`。
- CAN FD 数据域：`5 Mbps`，采样点 `75%`。
- 控制帧使用 8 字节数据和标准 CAN ID；ID 对应设备的 `can_node_id`，默认
  `1`。同一 CAN 网段中的左右夹爪必须配置为不同 ID。

本项目支持两种主机侧连接：

| `transport` | 用途 | 地址参数 |
|---|---|---|
| `zqwl` | ZQWL CDC-ACM CAN FD 适配器，节点自行配置 1M/5M | `port` |
| `socketcan` | ZLG、HCAN、PEAK 等提供 SocketCAN 接口的适配器 | `can_interface` |

### 1.1 ZQWL 串口权限

```bash
sudo usermod -aG dialout "$USER"
newgrp dialout
```

节点和 `gripper_can.py` 都会按现有 ZQWL 协议自动配置 CAN FD。不要同时运行
旧 CTAG 节点和新 OP3 节点，因为两者会争用同一个 CDC-ACM 设备。

### 1.2 SocketCAN 配置

节点只使用已经配置好的 SocketCAN 接口，不调用 `sudo`。每次 USB 适配器
重新枚举或接口重建后执行：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can \
  fd on bitrate 1000000 dbitrate 5000000 \
  sample-point 0.8 dsample-point 0.75
sudo ip link set can0 up
ip -details link show can0
```

左右夹爪在独立接口时通常使用 `can0`、`can1`。

也可以使用仓库脚本：

```bash
sudo ./deployment/scripts/enable_canfd.sh can0 1000000 5000000
sudo ./deployment/scripts/enable_canfd.sh can1 1000000 5000000
```

### 1.3 ZQWL UCANFD-100E 与 `zlgcan` 后端

ZQWL `UCANFD-100E` 的厂商工具确实通过 ZLG `zlgcan` API 访问，设备类型为
`ZCAN_USBCANFD_100U=42`，通信协议为 CAN FD 29 位扩展帧、默认 `1M/5M`。
本机资料目录
`/home/work/canfd_for_gripper/标准CAN FD兼容CAN协议资料/` 中的
`zcan_wrapper.py` 也明确封装了该 DLL。

但厂商随资料提供的是 Windows `zlgcan.dll`。AGILINK Linux SDK 中名为
`zlgcan` 的后端实际加载 `libusbcanfd.so`，只枚举 ZLG/CANFD USB
VID/PID；当前 ZQWL 设备枚举为 `3562:0101`，因此 Linux 下直接调用
`OmniPicker3.create_hand_by_zlgcan()` 会报告 `Device not found`。

在本 Linux 控制机上有两种可用方式：

1. 使用本项目已有的 `transport=zqwl` CDC CAN FD 后端（当前默认）；
2. 向厂商获取 Linux `libzlgcan.so`/UCANFD Linux SDK 后，再增加对应后端。

不要在 Linux 上把 ZQWL 设备直接配置为 `transport=zlgcan`，也不要尝试加载
Windows `zlgcan.dll`。`zqwl` 后端发送的仍然是 CAN FD 帧，不是 RS485 或经典
CAN。

## 2. 直接控制

`gripper.sh` 不依赖 ROS，适合首次接线和 CAN FD 排查。先停止占用适配器的
ROS 节点。

ZQWL：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/gripper.sh right open
./deployment/scripts/gripper.sh right close
./deployment/scripts/gripper.sh right position --target 500
```

SocketCAN：

```bash
./deployment/scripts/gripper.sh right open \
  --transport socketcan --interface can1
```

常用参数：

```bash
./deployment/scripts/gripper.sh right open \
  --speed 30 --force 60 --acceleration 60 --deceleration 60
```

`0` 表示张开，`1000` 表示闭合。脚本按官方 8 位位置字段换算，并默认发送
CAN FD + BRS。旧固件需要经典 CAN 兼容模式时使用 `--classic-can`。

只读状态不要求运动：

```bash
./deployment/scripts/gripper.sh right status \
  --transport socketcan --interface can1
```

节点还会按 `feedback_rate` 发送只读位置查询
`0x01130100 | can_node_id`，数据段为 2 字节读请求；夹爪返回 2 字节
little-endian 位置。因此 `allow_motion:=false` 时位置、开度和诊断仍会更新。
官方简化状态帧则在收到控制命令后上报故障和运动状态。

## 3. ROS 2 启动

单只夹爪：

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash

ros2 launch dual_nero_control right_gripper.launch.py \
  allow_motion:=false
```

确认 CAN、ID 和反馈链路后，再显式允许运动：

```bash
ros2 launch dual_nero_control right_gripper.launch.py \
  allow_motion:=true
```

SocketCAN 示例：

```bash
ros2 launch dual_nero_control right_gripper.launch.py \
  transport:=socketcan can_interface:=can1 allow_motion:=true
```

双臂夹爪：

```bash
ros2 launch dual_nero_control dual_grippers.launch.py \
  allow_motion:=false
```

MoveIt：

```bash
ros2 launch dual_nero_moveit_config moveit_execution.launch.py \
  dry_run:=false gripper:=true left_gripper:=true \
  gripper_allow_motion:=true left_gripper_allow_motion:=true
```

左右 ID 不重复时，MoveIt 启动参数也可以分别设置：

```bash
ros2 launch dual_nero_moveit_config moveit_execution.launch.py \
  gripper:=true left_gripper:=true \
  gripper_allow_motion:=true left_gripper_allow_motion:=true
```

当前 MoveIt 使用 `*_op3_joint1` 作为唯一主动关节，范围 `0..0.02 m`。
模型来自 AGILINK 技术资料页当前的 `OP3_P0_URDF_EC` 包，包含 16 个实体/参考
link 和 15 个 joint。厂商 URDF 未提供闭环约束的 mimic 参数，因此本项目保留
12 个被动旋转关节，不伪造联动比例。当前将连接件、力传感器和连接件合并为
`68 mm` 刚性件，OP3 安装面到捏合点估计为 `177 mm`，对应 `tool0` 到 TCP
`0.245 m`，仍需枢轴标定确认。

## 4. ROS 2 接口

接口与旧夹爪保持兼容：

| 名称 | 类型 | 说明 |
|---|---|---|
| `/<side>_gripper/position_cmd` | `std_msgs/Int32` | `0=张开`，`1000=闭合`；会限制到 `command_max` |
| `/<side>_gripper/speed_cmd` | `std_msgs/Int32` | 旧简化帧兼容接口；CAN FD 寄存器位置写不使用该字段 |
| `/<side>_gripper/position` | `std_msgs/Int32` | 上游位置换算到 `0..1000` |
| `/<side>_gripper/width` | `std_msgs/Float32` | 线性开度估计，配置的最大开度默认 120 mm |
| `/<side>_gripper/state` | `sensor_msgs/JointState` | 关节状态 |
| `/joint_states` | `sensor_msgs/JointState` | MoveIt/RViz 使用的共享状态 |
| `/<side>_gripper/status` | `diagnostic_msgs/DiagnosticArray` | 状态、故障、协议字节和反馈年龄 |
| `/<side>_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | MoveIt 夹爪动作 |
| `/<side>_gripper/enable` | `std_srvs/SetBool` | 启用或停止逻辑命令流 |
| `/<side>_gripper/emergency_stop` | `std_srvs/Empty` | 锁存软件急停并停止命令流 |
| `/<side>_gripper/clear_fault` | `std_srvs/Trigger` | 清除软件故障/急停锁存 |
| `/<side>_gripper/clear_obstruction` | `std_srvs/Trigger` | 向张开方向移动 120 counts |

运动参数：

| 参数 | 默认 | 说明 |
|---|---:|---|
| `allow_motion` | `false` | 第一层运动许可 |
| `can_fd` | `true` | 发送 CAN FD 帧 |
| `brs` | `true` | 数据相位使用 5 Mbps |
| `feedback_rate` | `20 Hz` | 控制/状态刷新率 |
| `feedback_timeout_sec` | `1.0` | 运动中反馈超时 |
| `auto_reconnect` | `true` | USB-CANFD 掉线或重新枚举后自动重开稳定路径 |
| `reconnect_interval_sec` | `2.0` | 自动重连失败后的重试间隔 |
| `reconnect_failure_threshold` | `2` | 连续 I/O 错误达到该次数后丢弃旧串口并重连 |
| `motion_speed_percent` | `50` | 旧简化帧兼容参数；CAN FD 寄存器位置写不携带速度 |
| `motion_force_percent` | `100` | 旧简化帧兼容参数；CAN FD 寄存器位置写不携带力限 |
| `motion_acceleration_percent` | `100` | 旧简化帧兼容参数 |
| `motion_deceleration_percent` | `100` | 旧简化帧兼容参数 |
| `position_tolerance` | `8` | `0..1000` 位置容差 |
| `joint_name` | `<side>_op3_joint1` | URDF/MoveIt 主关节 |
| `joint_open_m` / `joint_closed_m` | `0.0` / `0.02` | 官方 `joint1` 直线关节两端 |
| `parallel_gripper_width_mm` | `120` | `width` 话题的标称开度上限 |

ZQWL 使用 `/dev/serial/by-id/...` 稳定路径。适配器重新枚举导致
`/dev/ttyACM*` 编号变化时，节点会关闭失效的文件描述符并按
`reconnect_interval_sec` 重新打开同一稳定路径。重连成功后不会自动恢复此前
中断的运动；必须等到收到新的有效夹爪反馈，传输故障才会自动清除。

CAN FD 主路径当前写入目标位置寄存器；速度、加速度和力限制由固件默认策略
决定。旧简化帧的 `Force Cmd` 是百分比，不是 N 或 Nm 的闭环读数。

## 5. 官方协议摘要

### 5.1 CAN FD 寄存器控制

位置写入使用 29 位扩展帧：

```text
ID = 0x01130181       # device_id=1, 0x13/sub 0x01, write=1
DATA = target_i16      # 0..4095，小端
```

位置读取：

```text
ID = 0x01130101
DATA = 00 00
```

设备返回 2 字节 little-endian 实际位置。该路径已经通过右夹爪
`979 -> 950 -> 979` 小行程实测。

#### 行程 + 速度 + 电流控制

官方行程模式使用 `0x14/sub 0x00`：

```text
ID = 0x00140181
DATA = A0 + stroke_i16 + speed_rpm_i16 + current_ma_i16
```

- `A0`：mode 5 行程控制帧头
- `stroke_i16`：目标行程，单位 `0.01 mm`
- `speed_rpm_i16`：最大速度，`0..5000 rpm`
- `current_ma_i16`：最大电流，`0..3500 mA`

直接测试：

```bash
./deployment/scripts/gripper.sh right stroke \
  --target-mm 6.0 --speed-rpm 100 --current-ma 500 --timeout 8
```

该命令只发送一次行程目标并等待位置稳定。行程开口的机械零点需要现场标定，
首次使用应先做小行程验证。

### 5.2 旧简化协议（兼容路径）

下表来自官网 OmniPicker 手册第 6.3 节，当前仅用于经典 CAN/RS485 兼容。

下位控制帧，CAN ID = `can_node_id`：

| D0 | D1 | D2 | D3 | D4 | D5 | D6 | D7 |
|---|---|---|---|---|---|---|---|
| 0 | Pos | Vel | Force | Acc | Dec | 0 | 0 |

位置 `0` 为闭合、`0xFF` 为完全张开；其余字节 `0..0xFF` 映射最大值百分比。
50% 位置的完整帧示例：

```text
ID=1  DATA=00 7F FF FF FF FF 00 00
```

上位状态帧：

| D0 | D1 | D2 | D3 | D4 | D5-D7 |
|---|---|---|---|---|---|
| Fault | State | Pos | Vel | Force | 原控制帧 D5-D7 |

故障码：`0 none`、`1 overheat`、`2 overspeed`、`3 initialization`、
`4 limit`。状态码：`0 reached`、`1 moving`、`2 stalled`、`3 object dropped`。

## 6. 急停边界

OP3 简化 CAN 协议没有提供“物理失能电机”的确认字段。本节点的
`emergency_stop` 会立即停止下发目标、锁存软件急停并阻止后续运动；它不能
替代硬件急停、24 V 电源切断或已验证的驱动器失能回路。上电后夹爪会按固件
逻辑自动使能并可能自动闭合，首次接线必须清空手指行程。

## 7. 首验顺序

1. 断开机械臂规划，执行 `allow_motion:=false`，确认适配器打开和诊断正常。
2. 核对左右 `can_node_id`，确保 ID 不冲突。
3. 用 `gripper.sh` 做 10% 以内的小幅往返，确认位置字节方向。
4. 低速、低力执行 `open -> close -> open`，记录实际 120 mm 行程中的接触点。
5. 再执行 `test_gripper_estop.py` 和 MoveIt 小幅动作验收。
6. 完成机械几何/TCP 标定后，才允许把夹爪位置纳入抓取策略和自动数据采集。

## 8. 指尖传感器 CAN FD 寄存器

两片指尖传感器由 OP3 控制器通过寄存器 `0x06` 暴露，不再单独占用 USB 串口。
请求使用 29 位扩展帧，数据区为 1 字节查询码；应答仍使用相同扩展帧 ID。

### 8.1 CAN ID 与查询

29 位 ID 的构成：

```text
bit28-24 sub | bit23-18 reg 高6位 | bit17-16 reg 低2位 |
bit15-8 product=0x01 | bit7 R/W | bit6-0 device_id
```

| 寄存器 | 子寄存器 | CAN ID (device_id=1) | 用途 |
|---|---:|---:|---|
| `0x06` | `0x00` | `0x00060101` | 一次读取面 A + 面 B |
| `0x06` | `0x01` | `0x01060101` | 面 A |
| `0x06` | `0x02` | `0x02060101` | 面 B |
| `0x13` | `0x01` | `0x01130101` | 位置只读查询 |

查询数据：

| data[0] | 含义 |
|---:|---|
| `0x00` | 读取当前数据帧 |
| `0x01` | 读取传感器数量/点数 |
| `0x02` | 读取点数元数据 |
| `0x03` | 读取单点数据长度 |
| `0x04` | 读取回复帧数 |

数据应答格式为 `总帧数(1B), 帧序号(1B), 面A数据, 面B数据`。当前固件每个面
返回 24 字节；现场六维力固件将其解释为 `6 x float32(LE)`，即
`Fx Fy Fz Mx My Mz`。节点同时发布原始 U16 视图，便于切换到阵列触觉固件。

ZQWL 的 CDC 应答帧在长度字节中填写实际载荷长度（例如 `0x20=32B`、
`0x40=64B`），而主机请求使用 CAN FD DLC 编码；解析器同时兼容这两种形式。

### 8.2 ROS 2 话题

`dual_grippers.launch.py` 会默认在同一 CAN FD 适配器上轮询寄存器 `0x06`，
不会启动第二个进程争用总线：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/left_gripper/tactile/a` | `dual_nero_gripper_ft_sensor_msgs/msg/SixAxisForce` | 左夹爪面 A |
| `/left_gripper/tactile/b` | `dual_nero_gripper_ft_sensor_msgs/msg/SixAxisForce` | 左夹爪面 B |
| `/right_gripper/tactile/a` | `dual_nero_gripper_ft_sensor_msgs/msg/SixAxisForce` | 右夹爪面 A |
| `/right_gripper/tactile/b` | `dual_nero_gripper_ft_sensor_msgs/msg/SixAxisForce` | 右夹爪面 B |
| `/<side>_gripper/tactile/{a,b}/raw` | `std_msgs/msg/UInt16MultiArray` | 原始 U16 视图 |

可用 `publish_tactile:=false` 关闭触觉轮询，或用 `tactile_rate:=1000.0`
修改频率；CAN FD 裸轮询实测约 1012 Hz，ROS 双话题实测约 870 Hz。

### 8.3 直接检查

先停止占用同一 ZQWL/SocketCAN 适配器的 ROS 节点，再运行只读工具：

```bash
cd /home/work/nero_duo_arm

# ZQWL CAN FD
./deployment/scripts/gripper_ft_canfd.py right --rate 20
./deployment/scripts/gripper_ft_canfd.py left --rate 20

# SocketCAN（接口必须已配置为 CAN FD 1M/5M）
./deployment/scripts/gripper_ft_canfd.py right \
  --transport socketcan --interface can1 --rate 20
```

### 8.4 旧 RS485 兼容

旧的 `gripper_rs485.py`、`gripper_ft_rs485.py` 和
`dual_nero_gripper_ft_sensor/gripper_ft_rs485_node.py` 仍保留，仅用于旧硬件
或故障对照。CAN FD 与 RS485 不要同时接；同一台 OP3 只有一个通信模式生效。

