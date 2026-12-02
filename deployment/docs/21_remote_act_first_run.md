# SIMPLE NERO/OP3 ACT 瓶子真机首跑

这是 `REMOTE_ACT_FIRST_RUN.md` 的本地可执行修订版。目标环境已按下面两台机器拆分：

```text
GPU / policy host: 10.10.6.11
  server config: /Data/zhiyuan/SIMPLE/configs/server_nero_act_bottle.yaml
  checkpoint:    /Data/zhiyuan/checkpoints/nero_pick_bottle_act_v1b/checkpoints/003000/pretrained_model

NERO control host: /home/work
  repo:          /home/work/nero_duo_arm
  LeRobot:       /home/work/miniforge3/envs/lerobot
```

策略契约是 `right7 + left7 + right_gripper_width + left_gripper_width`，共
16 维；30 Hz；`chunk_size/n_action_steps = 50`；左腕图像在控制机插件侧置黑。

本现场只安装右夹爪，右夹爪和指尖传感器走 CAN FD（ZQWL 1M/5M BRS，
右侧适配器 `6A649697220A`）。因此 bridge 按“左侧固定 `0.09 m`、不发布左侧
夹爪命令、右侧要求真实反馈”的显式模式运行。训练数据中左臂 7 关节和左夹爪宽度
本来就是常量，不能把该模式误认为左右夹爪都已连接。

> 安全前提：机械臂工作区内无人，硬件急停可用，现场有观察员。任何时候出现
> 异常运动、夹爪 fault、控制门关闭或反馈超时，先按急停，不要继续排障。

## 0. GPU 主机：确认模型并启动 policy server

先确认 checkpoint 和配置存在。注意 checkpoint 在
`/Data/zhiyuan/checkpoints`，不在 `/Data/zhiyuan/SIMPLE/checkpoints`：

```bash
ssh zhiyuan@10.10.6.11 '
  set -e
  test -f /Data/zhiyuan/SIMPLE/configs/server_nero_act_bottle.yaml
  test -f /Data/zhiyuan/checkpoints/nero_pick_bottle_act_v1b/checkpoints/003000/pretrained_model/config.json
  nvidia-smi --query-gpu=index,name,memory.free,memory.total \
    --format=csv,noheader
  ss -ltn | grep ":7447 " || true
'
```

如果有旧 server 占用远端 7447，先停止：

```bash
ssh zhiyuan@10.10.6.11 \
  "pkill -f '[l]erobot_policy_server' || true; sleep 2; ss -ltn | grep ':7447 ' || true"
```

如果控制机本地 7447 已被旧 `ssh -N` 隧道占用，先关闭旧隧道；下面的组合启动
命令需要自己创建本地转发：

```bash
pkill -f 'ssh -N.*7447:127.0.0.1:7447' || true
ss -ltnp | grep ':7447' || true
```

在控制机打开一个常驻终端，同时建立 SSH 隧道并前台启动 policy server。
`GPU=0` 或 `GPU=1` 按上一步的显存情况选择：

```bash
GPU=0
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
  -L 7447:127.0.0.1:7447 zhiyuan@10.10.6.11 \
  "cd /Data/zhiyuan/SIMPLE && exec env CUDA_VISIBLE_DEVICES=${GPU} ./real_robot/start_policy_server.sh"
```

保持该终端运行，直到看到全部三行关键信息：

```text
deployment=nero-bimanual-joint16-act-bottle
horizon=1.667s
Policy server ready: deployment=nero-bimanual-joint16-act-bottle
```

另开控制机终端确认本地隧道已监听：

```bash
ss -ltn | grep '127.0.0.1:7447'
```

如果 GPU 端 server 已经由其他终端启动，则只需单独开隧道：

```bash
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=30 \
  -L 7447:127.0.0.1:7447 zhiyuan@10.10.6.11
```

## 1. 控制机：安装并验证 `zero_camera_keys` 插件

```bash
cd /home/work/nero_duo_arm

if git apply --check zero_camera_keys.patch 2>/dev/null; then
  git apply zero_camera_keys.patch
fi
git diff -- lerobot_robot_nero/lerobot_robot_nero/bimanual.py \
  lerobot_robot_nero/lerobot_robot_nero/config_bimanual.py | grep -q zero_camera_keys || {
  echo "zero_camera_keys 补丁未生效" >&2
  exit 1
}

source /opt/ros/humble/setup.bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH \
    -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    /home/work/miniforge3/envs/lerobot/bin/python -m pip install -e \
    /home/work/nero_duo_arm/lerobot_robot_nero --no-deps \
    --config-settings editable_mode=compat

env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH \
    -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    /home/work/miniforge3/envs/lerobot/bin/python - <<'PY'
from dataclasses import fields
from lerobot_robot_nero import NeroBimanualConfig
assert 'zero_camera_keys' in {field.name for field in fields(NeroBimanualConfig)}
print('OK: zero_camera_keys support')
PY

./deployment/scripts/joint16_check.sh
```

最后应看到 `CHECK OK`。若当前已有 bridge/rollout 在运行，脚本可能提示
`已存在 rollout 或 bridge 进程`，这不会改变检查结果，但后续步骤不要重复启动。

## 2. 控制机：启动驱动、相机、右夹爪只读反馈和 MoveIt

第一轮使用右夹爪只读反馈；这一步启动的 bridge 是空闲 stream，不会有动作，
随后会在 dry-run 前替换掉：

```bash
cd /home/work/nero_duo_arm
source /opt/ros/humble/setup.bash

# 此时不能有 ROS 夹爪节点占用右侧 ZQWL 适配器
fuser -v /dev/serial/by-id/usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00 2>&1 || true
/usr/bin/python3 deployment/scripts/gripper.sh right open

JOINT16_GRIPPER_MOTION=false \
JOINT16_GRIPPER_BACKEND=canfd \
JOINT16_LEFT_GRIPPER_PRESENT=false \
./deployment/scripts/joint16_start_local.sh
./deployment/scripts/joint16_move_home.sh
```

`joint16_start_local.sh` 现在会在返回前自动检查右夹爪反馈和三路压缩图像；
任一项不通过会直接失败并提示查看 tmux 日志。

`joint16_move_home.sh` 会列出当前/目标关节。确认工作区安全后输入 `MOVE`。
左右臂目标均为：

```text
[-0.07127925, -1.36069359, 0.02806489, 1.88160456,
  0.04045673, 0.00094248, 1.57072651]
```

最终应看到 `MAX_HOME_ERROR_RAD <= 0.02`。查看 tmux 日志：

```bash
tmux attach -t joint16
# Ctrl-b d 退出 tmux，不要 Ctrl-c 关闭节点
```

## 3. 控制机：bridge dry-run 与观测硬校验

先只停 bridge，保留 drivers、cameras、只读夹爪和 MoveIt：

```bash
pkill -f '[b]imanual_vla_bridge.launch.py' || true
pkill -f '[d]ual_nero_bimanual_vla_bridge' || true
sleep 2
```

在一个终端启动 dry-run 并保持运行：

```bash
cd /home/work/nero_duo_arm
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py \
  action_schema:=joint16 \
  execution_mode:=dry_run \
  allow_real_motion:=false \
  gripper_enabled:=false \
  allow_gripper_motion:=false \
  camera_scene_key:=base_0_rgb \
  camera_left_wrist_key:=left_wrist_0_rgb \
  camera_right_wrist_key:=right_wrist_0_rgb \
  left_gripper_present:=false \
  left_gripper_hold_width_m:=0.09 \
  max_joint_step_rad:=0.02
```

另开终端读取一次观测：

```bash
cd /home/work/nero_duo_arm
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    /home/work/miniforge3/envs/lerobot/bin/python - <<'PY'
import numpy as np
from lerobot_robot_nero import NeroBimanual, NeroBimanualConfig

cfg = NeroBimanualConfig(
    action_schema='joint16',
    scene_camera_key='base_0_rgb',
    left_wrist_camera_key='left_wrist_0_rgb',
    right_wrist_camera_key='right_wrist_0_rgb',
    zero_camera_keys='left_wrist_0_rgb',
    scene_image_width=224, scene_image_height=224,
    left_wrist_image_width=224, left_wrist_image_height=224,
    right_wrist_image_width=224, right_wrist_image_height=224,
)
with NeroBimanual(cfg) as robot:
    obs = robot.get_observation()
    state = {k: float(v) for k, v in obs.items() if np.isscalar(v)}
    images = {k: v for k, v in obs.items() if getattr(v, 'ndim', 0) == 3}
    print('state:', len(state), state)
    print('images:', {k: v.shape for k, v in images.items()})
    assert len(state) == 16
    assert abs(state['left_gripper_width'] - 0.09) < 1e-9
    assert set(images) == {'base_0_rgb', 'left_wrist_0_rgb', 'right_wrist_0_rgb'}
    assert all(v.shape == (224, 224, 3) for v in images.values())
    assert int(images['left_wrist_0_rgb'].max()) == 0
    print('OK: 16-D state, 224x224 images, masked left wrist')
PY
```

三项断言必须全部通过。`zero_camera_keys` 是控制机插件在推理前置黑，不是要求
bridge 端原始左腕图像本身全黑。

同时单独检查右夹爪反馈：

```bash
cd /home/work/nero_duo_arm
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
/usr/bin/python3 deployment/scripts/check_gripper_feedback.py \
  --timeout 5 --sides right
```

该检查要求右侧满足：`can_connected=true`、`feedback_fresh=true`、
`feedback_position` 非空、无 fault、无 estop。`can_connected=true` 只表示
USB-RS485 适配器打开；只有 `feedback_fresh=true` 才说明夹爪控制器真正回传了
位置。bridge 会在 16-D state 中把左侧宽度补为训练常量 `0.09 m`。

同时检查三路压缩图像都不是低频、掉线或旧帧：

```bash
/usr/bin/python3 deployment/scripts/check_camera_frames.py \
  --timeout 6 --min-hz 8
```

正常应输出三行 `OK`。如果右腕 D405 出现
`right_wrist_0_rgb ... stale`，先停止所有残留的
`realsense2_camera_node --node-name probe_camera` 进程，再检查右腕 USB 线/接口；
不要用提高 bridge stale 阈值来掩盖相机反复断开。

## 4. 控制机：夹爪关闭的低速空动作

移除瓶子并清空桌面。停止 dry-run bridge，换成不控制夹爪的 stream：

```bash
cd /home/work/nero_duo_arm
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py \
  action_schema:=joint16 \
  execution_mode:=stream \
  allow_real_motion:=true \
  gripper_enabled:=false \
  allow_gripper_motion:=false \
  camera_scene_key:=base_0_rgb \
  camera_left_wrist_key:=left_wrist_0_rgb \
  camera_right_wrist_key:=right_wrist_0_rgb \
  left_gripper_present:=false \
  left_gripper_hold_width_m:=0.09 \
  max_joint_step_rad:=0.02 \
  max_gripper_step_m:=0.02 \
  stream_command_rate_hz:=50.0 \
  stream_feedback_timeout_sec:=0.75
```

在可见交互终端启动本地 rollout 封装脚本：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_act_bottle_rollout.sh
```

等待以下两行出现，并确认 bridge 无 fault、两臂仍在训练 home：

```text
Captured initial robot position (16 keys)
Using configured robot reset position (16 keys)
```

有观察员和硬件急停就位后输入：

```text
/start
```

让空抓取/抬升周期运行；任何异常输入 `/stop`，必要时立即按硬件急停。正常结束后：

```text
/stop
```

然后在该 rollout 终端按 `Ctrl-C` 退出，并停止 stream bridge 终端。

## 5. 控制机：右侧 CAN FD 夹爪可动的瓶子运行

先清掉上一轮本地进程，避免夹爪节点仍处于只读模式：

```bash
tmux kill-session -t joint16 2>/dev/null || true
pkill -f '[b]imanual_vla_bridge.launch.py' || true
pkill -f '[d]ual_nero_bimanual_vla_bridge' || true
pkill -f '[d]ual_nero_drivers.launch.py' || true
pkill -f '[a]ll_cameras.launch.py' || true
pkill -f '[d]ual_grippers.launch.py' || true
pkill -f '[l]eft_gripper_node' || true
pkill -f '[r]ight_gripper_node' || true
pkill -f '[m]oveit_execution.launch.py' || true
sleep 2
```

用右侧 CAN FD 可动夹爪重新启动整套本地节点：

```bash
cd /home/work/nero_duo_arm
source /opt/ros/humble/setup.bash
JOINT16_GRIPPER_MOTION=true \
JOINT16_GRIPPER_BACKEND=canfd \
JOINT16_LEFT_GRIPPER_PRESENT=false \
./deployment/scripts/joint16_start_local.sh
./deployment/scripts/joint16_move_home.sh
```

这组参数会同时设置：

```text
右侧夹爪节点: transport=zqwl, can_fd=true, brs=true, allow_motion=true,
              enable_motor=true, publish_tactile=true
左侧夹爪节点: 不启动
bridge:       gripper_enabled=true, allow_gripper_motion=true,
              left_gripper_present=false, left_gripper_hold_width_m=0.09
```

输入 `MOVE` 回到训练 home 后，把瓶子放到：

```text
world x = 0.35 m, y = -0.30 m
直径约 48 mm，高约 171 mm，质量约 200 g
```

开跑前硬检查右夹爪：

```bash
source /opt/ros/humble/setup.bash
source /home/work/nero_duo_arm/ros2_ws/install/setup.bash
ros2 topic echo /right_gripper/status --once
ros2 topic hz /right_gripper/width
ros2 topic hz /camera_right_wrist/color/image_raw/compressed
```

也可以直接跑同一项前置检查：

```bash
/usr/bin/python3 /home/work/nero_duo_arm/deployment/scripts/check_gripper_feedback.py \
  --timeout 5 --sides right
```

打开右夹爪到训练初始宽度：

```bash
ros2 topic pub --once /right_gripper/position_cmd std_msgs/msg/Int32 "{data: 0}"
sleep 2
ros2 topic echo /right_gripper/width --once
```

宽度应接近 `90 mm`（约 `0.09 m`）。确认张开后再把瓶子放到指定位置。

必须满足：反馈持续约 20 Hz；`state` 不是 `fault`；`estop_latched: false`；
`fault_reason` 为空；`enabled: true` 或 `auto_enable_on_command: true`；宽度反馈
非空且新鲜。任一项不满足时不要 `/start`。

在另一个可见终端启动 rollout：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_act_bottle_rollout.sh
```

等待 `Captured initial robot position (16 keys)` 和
`Using configured robot reset position (16 keys)`，确认两臂在 home、右夹爪约为
`0.09 m`、工作区无人后输入：

```text
/start
```

策略会执行完整的 50-action chunk，不要在客户端或 server 配置里把
`n_action_steps` 改成 10/25。

## 6. 停止与复位

异常时优先：

```text
/stop
```

并同时按硬件急停。正常完成后同样先 `/stop`，再按 `Ctrl-C` 退出 rollout。
随后停 stream bridge、回到训练 home：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/joint16_move_home.sh
```

最后关闭本地节点：

```bash
tmux kill-session -t joint16 2>/dev/null || true
```

GPU 端 policy server 终端按 `Ctrl-C`；SSH 隧道会随该终端关闭。

## 7. 常见阻断

- `zero_camera_keys contains unknown cameras`：插件版本与相机 key 不一致，重新
  执行第 1 步并确认 `left_wrist_0_rgb` 拼写。
- `local 7447 not listening`：policy server 或 SSH 隧道没有启动，先回到第 0 步。
- `no right gripper width feedback received`：右夹爪没有回传。
  `can_connected=true` 只表示 ZQWL CAN FD 适配器打开；检查夹爪 24 V、CAN_H/CAN_L、
  终端电阻、设备 ID `1` 和 1M/5M 配置，直到 `check_gripper_feedback.py --sides
  right` 返回 OK。
- `camera image 'right_wrist_0_rgb' is stale`：右腕 D405 掉线。检查
  `rs-enumerate-devices -s` 是否列出 `261122272091`，清理残留 `probe_camera`，
  并检查右腕 USB 3 线缆、接口和供电；确认三路压缩图像都通过
  `check_camera_frames.py`。
- 左侧不再需要硬件反馈。bridge 必须带 `left_gripper_present=false`，否则仍会
  等待 `/left_gripper/width` 并报 `no left gripper width feedback received`。
- `127.0.0.1:7447` 在监听但 rollout 连不上：本地监听可能只是失效的旧隧道；
  关闭旧 `ssh -N` 后重新建立，并确认 GPU 端 7447 有
  `lerobot_policy_server`。
- `bridge schema is ... expected 'joint16'`：旧的 non-joint16 bridge 没有退出，
  按第 3 步或第 5 步的 `pkill` 清理后重启。
- `allow_motion is false` 或夹爪命令被拒绝：第二轮必须使用
  `JOINT16_GRIPPER_MOTION=true` 重启整套本地节点，不能沿用第一轮的只读夹爪。
- `n_action_steps` 相关 mismatch：使用
  `/Data/zhiyuan/SIMPLE/configs/server_nero_act_bottle.yaml`，不要覆盖成
  joint16 苹果配置的 25 步。
