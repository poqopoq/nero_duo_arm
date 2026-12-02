# NERO 拖动示教到 LeRobot 与训练

本文使用 NERO 原生 freedrive 和 `joint16` 契约，通过 LeRobot 现成的
`lerobot-record` 直接生成 LeRobot v3 数据集。

```text
freedrive 人工拖动
  -> bimanual_vla_bridge (joint16, dry_run)
  -> nero_drag_teach teleoperator
  -> lerobot-record
  -> LeRobot v3 dataset
  -> 训练时图像增广
  -> SmolVLA / ACT
```

> 安全前提：机械臂工作区内无人，软件急停可用，现场有人监护。拖动期间禁止
> MoveIt、轨迹桥或其他节点向机械臂发送运动命令。

## 1. 数据契约

```text
observation.state[16] =
  right_nero_joint_1..7,
  left_nero_joint_1..7,
  right_gripper_width,
  left_gripper_width

action[16] = 拖动示教的目标状态
```

- 关节单位 `rad`；
- 夹爪宽度单位 `m`；
- 默认 `30 FPS`；
- 图像键为 `observation.images.side`、`left_wrist`、`right_wrist`；
- 只连接右夹爪时，左夹爪通道固定为配置的 `left_gripper_hold_width_m`。

## 2. 安装插件

```bash
cd /home/work/nero_duo_arm
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH \
    -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    /home/work/miniforge3/envs/lerobot/bin/python -m pip install -e \
    /home/work/nero_duo_arm/lerobot_robot_nero --no-deps \
    --config-settings editable_mode=compat
```

确认录制定制 teleoperator 已被发现：

```bash
/home/work/miniforge3/envs/lerobot/bin/lerobot-record --help \
  | grep nero_drag_teach
```

## 3. 启动驱动、相机和夹爪反馈

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

驱动：

```bash
ros2 launch dual_nero_control dual_nero_drivers.launch.py \
  can_left:=can_left can_right:=can_right \
  speed_percent:=5 auto_enable:=true \
  tcp_offset:='[0.276, 0.0, -0.0235, -1.5708, 0.0, -1.5708]'
```

相机：

```bash
ros2 launch dual_nero_cameras all_cameras.launch.py
```

夹爪只读反馈：

```bash
ros2 launch dual_nero_control dual_grippers.launch.py \
  allow_motion:=false enable_motor:=false
```

只有右夹爪时，使用右侧夹爪 launch，并在下面的 bridge 中设置
`left_gripper_present:=false left_gripper_hold_width_m:=0.09`。

## 4. 启动只读 bridge

```bash
ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py \
  action_schema:=joint16 \
  execution_mode:=dry_run \
  allow_real_motion:=false \
  gripper_enabled:=false \
  allow_gripper_motion:=false \
  left_gripper_present:=true \
  left_gripper_hold_width_m:=0.09
```

录制期间 bridge 必须是 `dry_run`。`nero_drag_teach` 会在连接时拒绝非
`dry_run` bridge，防止 `lerobot-record` 的 `send_action` 驱动真机。

## 5. 进入 freedrive

要求 NERO 固件 v1.12 及以上。左右分别执行：

```bash
ros2 service call /left/control_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /left/enable_agx_arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /left/set_freedrive std_srvs/srv/SetBool "{data: true}"

ros2 service call /right/control_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /right/enable_agx_arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: true}"
```

确认：

```bash
ros2 topic echo --once /left/feedback/freedrive_active
ros2 topic echo --once /right/feedback/freedrive_active
```

## 6. 一键录制

```bash
cd /home/work/nero_duo_arm

DATASET_REPO_ID=local/nero_drag_pick \
EPISODES=50 \
EPISODE_TIME_S=15 \
RESET_TIME_S=8 \
./deployment/scripts/drag_teach_record.sh \
  /home/work/datasets/lerobot/nero_drag_pick \
  "pick up the block and place it in the box"
```

脚本会：

1. 检查 bridge 是否为 `joint16 + dry_run`；
2. 检查 joint/gripper feedback 是否就绪；
3. 调用标准 `lerobot-record`；
4. 录制完成后校验 state/action 连续性、FPS 和相机特征。

录制快捷键：

- 右方向键或 `n`：提前结束当前 episode；
- 左方向键或 `r`：丢弃并重录当前 episode；
- Esc 或 `q`：停止录制。

需要屏幕预览时：

```bash
DISPLAY_DATA=true ./deployment/scripts/drag_teach_record.sh \
  /home/work/datasets/lerobot/nero_drag_pick \
  "pick up the block and place it in the box"
```

## 7. 退出 freedrive

```bash
ros2 service call /left/set_freedrive std_srvs/srv/SetBool "{data: false}"
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: false}"
```

退出后确认姿态稳定，再松手。`leader` 模式下不要直接失能电机。

## 8. 单独校验数据集

```bash
/home/work/miniforge3/envs/lerobot/bin/python \
  deployment/scripts/check_drag_teach_dataset.py \
  /home/work/datasets/lerobot/nero_drag_pick \
  --strict
```

输出中重点看：

```text
action[t] - state[t+1]: median=... p95=... max=...
max |dt - 1/fps|: ...
```

`p95` 建议先以 `0.10` 为阈值。明显偏大时检查 bridge 请求延迟、夹爪反馈和
录制负载，不要直接开始训练。

## 9. 训练时增广

图像增广由 LeRobot 在训练阶段完成，不修改磁盘上的原始数据：

```bash
DATASET_REPO_ID=local/nero_drag_pick \
POLICY_REPO_ID=local/nero_drag_pick_smolvla \
STEPS=20000 SAVE_FREQ=2000 BATCH_SIZE=8 \
./deployment/scripts/train_xense_nero_smolvla.sh \
  /home/work/datasets/lerobot/nero_drag_pick \
  /home/work/checkpoints/nero_drag_pick_smolvla \
  --dataset.image_transforms.enable=true \
  --dataset.image_transforms.backend=gpu
```

对关节轨迹做时间缩放、噪声或起点扰动属于轨迹增广，不是图像增广。第一版
模型稳定前不要启用；启用后必须检查关节限位、碰撞和低速回放。

## 10. 部署

训练和部署必须保持同一 `joint16` 契约。GPU policy server 以
`deployment/config/server_nero_joint16.yaml` 为模板修改 checkpoint 路径；
控制机 bridge 使用：

```bash
ros2 launch dual_nero_vla_bridge bimanual_vla_bridge.launch.py \
  action_schema:=joint16 \
  execution_mode:=stream \
  allow_real_motion:=true \
  gripper_enabled:=true \
  allow_gripper_motion:=true
```

真机首次运行必须先 dry-run、`ik_dry_run`、低速 stream，并保持现场监护。
