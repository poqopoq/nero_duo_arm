# NERO 拖动示教到 LeRobot 与训练

使用 NERO freedrive 采集右臂关节、右夹爪和三路相机，直接生成 LeRobot v3 数据，
再完成裁剪、上传和 SmolVLA 训练。

```text
NERO freedrive -> bimanual_vla_bridge(joint16,dry_run) -> nero_drag_teach
-> lerobot-record -> LeRobot v3 -> trim/validate -> upload/train
```

> 安全：工作区清空、有人监护、软件急停可用。拖动期间禁止 MoveIt、轨迹桥或其他
> 节点向机械臂发送运动命令。

## 1. 数据契约

```text
observation.state[16] =
  right_j1..j7, left_j1..j7, right_gripper_width, left_gripper_width
action[16] = 下一帧拖动目标
```

关节为 `rad`，夹爪为 `m`，默认 `30 FPS`。图像键为
`observation.images.side/left_wrist/right_wrist`。当前只有右夹爪，左夹爪固定
`0.09 m`。

## 2. 安装与编译

```bash
cd /home/work/nero_duo_arm
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH \
    -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION \
    /home/work/miniforge3/envs/lerobot/bin/python -m pip install -e \
    /home/work/nero_duo_arm/lerobot_robot_nero --no-deps \
    --config-settings editable_mode=compat

cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select dual_nero_control
```

确认插件：

```bash
/home/work/miniforge3/envs/lerobot/bin/lerobot-record --help | grep nero_drag_teach
```

## 3. 一键启动

抓取采集使用方案 A：夹爪允许命令，启动时不使能，第一次开合命令时自动使能。

```bash
cd /home/work/nero_duo_arm

DRAG_TEACH_AUTO_ENABLE=false \
DRAG_TEACH_GRIPPER_ALLOW_MOTION=true \
DRAG_TEACH_GRIPPER_ENABLE_MOTOR=false \
DRAG_TEACH_GRIPPER_SPEED_PERCENT=20 \
DRAG_TEACH_GRIPPER_FORCE_PERCENT=30 \
DRAG_TEACH_GRIPPER_ACCELERATION_PERCENT=50 \
DRAG_TEACH_GRIPPER_DECELERATION_PERCENT=50 \
./deployment/scripts/drag_teach_start_local.sh
```

脚本会清理旧进程，恢复 teaching/leader 模式，启动双臂驱动、三路相机、右侧 CAN FD
夹爪和 `joint16 + dry_run` bridge，并预检相机、夹爪和 bridge。

```bash
tmux attach -t drag_teach  # 0=drivers 1=cameras 2=gripper 3=bridge
```

正常状态：

```text
state_ready: True
state_error: None
schema: joint16
dry_run: True
left_gripper_present: False
```

## 4. 进入 freedrive

右臂：

```bash
ros2 service call /right/control_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /right/enable_agx_arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: true}"
ros2 topic echo --once /right/feedback/freedrive_active  # data: true
```

左臂参与拖动时对 `/left` 执行同样命令；只采右臂时左侧保持静止但驱动必须在线。

## 5. 双人采集

第一人拖动右臂，第二人控制夹爪：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/drag_teach_gripper.sh open
./deployment/scripts/drag_teach_gripper.sh close
./deployment/scripts/drag_teach_gripper.sh position 500
```

`0=全开，1000=全闭`。`motion_force_percent` 是力百分比，不是牛顿闭环值。开始
episode 前保持张开，接近物体后闭合，到放置点再张开。所有 episode 使用同一组
速度/力度。

录制：

```bash
DATASET_REPO_ID=local/nero_drag_pick_gripper_smoke \
EPISODES=1 EPISODE_TIME_S=20 RESET_TIME_S=5 \
./deployment/scripts/drag_teach_record.sh \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  "pick up the bottle and place it in the white box"
```

追加：

```bash
DATASET_REPO_ID=local/nero_drag_pick_gripper_smoke \
RESUME=true EPISODES=49 EPISODE_TIME_S=20 RESET_TIME_S=5 \
./deployment/scripts/drag_teach_record.sh \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  "pick up the bottle and place it in the white box"
```

快捷键：`n/→` 结束，`r/←` 重录，`q/Esc` 停止。

## 6. 退出与校验

```bash
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: false}"
ros2 service call /left/set_freedrive std_srvs/srv/SetBool "{data: false}"

/home/work/miniforge3/envs/lerobot/bin/python \
  deployment/scripts/check_drag_teach_dataset.py \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2 --strict
```

重点检查 state/action 对齐、右夹爪是否开合、三路相机是否完整，以及抓放是否成功。

## 7. 回看

```bash
/home/work/miniforge3/envs/lerobot/bin/python -m lerobot.scripts.lerobot_dataset_viz \
  --repo-id local/nero_drag_pick_gripper_smoke \
  --root /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  --episode-index 0
```

无桌面时用 Foxglove：

```bash
/home/work/miniforge3/envs/lerobot/bin/python -m lerobot.scripts.lerobot_dataset_viz \
  --repo-id local/nero_drag_pick_gripper_smoke \
  --root /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  --episode-index 0 --display-mode foxglove --host 0.0.0.0 --web-port 8765
# 连接 ws://<机器人IP>:8765
```

## 8. 裁剪

LeRobot 自带编辑 CLI 不能按帧裁剪，使用本仓库工具生成候选区间：

```bash
cd /home/work/nero_duo_arm
/home/work/miniforge3/envs/lerobot/bin/python \
  deployment/scripts/trim_lerobot_dataset.py \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  --repo-id local/nero_drag_pick_gripper_smoke \
  --margin-sec 3.0 --merge-gap-sec 0.0 \
  --suggest-json /home/work/datasets/lerobot/nero_drag_pick_gripper_2_trim_ranges.json
```

编辑 JSON，把失败片段设为 `"keep": false`。同一个 `group` 会拼接成一个输出
episode；需要拆分多次抓放时使用 `ep0_a`、`ep0_b` 等组名。

执行裁剪：

```bash
/home/work/miniforge3/envs/lerobot/bin/python \
  deployment/scripts/trim_lerobot_dataset.py \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2 \
  --ranges-file /home/work/datasets/lerobot/nero_drag_pick_gripper_2_trim_ranges.json \
  --output-root /home/work/datasets/lerobot/nero_drag_pick_gripper_2_trimmed \
  --new-repo-id local/nero_drag_pick_gripper_2_trimmed --parallel-encoding
```

`--margin-sec 3 --merge-gap-sec 0`：每集保留一个连续区间，内部完全不动。
需要只在外边界留 3 秒但删除内部停顿时，用
`--margin-sec 0.5 --outer-margin-sec 2.5 --merge-gap-sec 0`。

裁剪后再次运行 `check_drag_teach_dataset.py --strict`。

## 9. 上传

只上传裁剪后的正式数据：

```bash
rsync -avP --info=progress2 \
  /home/work/datasets/lerobot/nero_drag_pick_gripper_2_trimmed/ \
  zhiyuan@10.10.6.11:/Data/zhiyuan/datasets/lerobot/nero_drag_pick_gripper_2_trimmed/
```

服务器检查：

```bash
/home/zhiyuan/miniforge3/envs/lerobot/bin/python - <<'PY'
import json
from pathlib import Path
root = Path('/Data/zhiyuan/datasets/lerobot/nero_drag_pick_gripper_2_trimmed')
info = json.loads((root / 'meta/info.json').read_text())
print(info['total_episodes'], info['total_frames'], info['fps'])
PY
```

## 10. 训练

先跑 20 步冒烟：

```bash
cd /home/zhiyuan/nero_duo_arm

DATASET_REPO_ID=local/nero_drag_pick_gripper_2_trimmed \
POLICY_REPO_ID=local/nero_drag_pick_gripper_smolvla_smoke \
STEPS=20 SAVE_FREQ=20 BATCH_SIZE=2 \
./deployment/scripts/train_xense_nero_smolvla.sh \
  /Data/zhiyuan/datasets/lerobot/nero_drag_pick_gripper_2_trimmed \
  /Data/zhiyuan/checkpoints/nero_drag_pick_gripper_smolvla_smoke \
  --dataset.image_transforms.enable=true \
  --dataset.image_transforms.backend=gpu
```

正式训练：

```bash
DATASET_REPO_ID=local/nero_drag_pick_gripper_2_trimmed \
POLICY_REPO_ID=local/nero_drag_pick_gripper_smolvla \
STEPS=20000 SAVE_FREQ=2000 BATCH_SIZE=8 \
./deployment/scripts/train_xense_nero_smolvla.sh \
  /Data/zhiyuan/datasets/lerobot/nero_drag_pick_gripper_2_trimmed \
  /Data/zhiyuan/checkpoints/nero_drag_pick_gripper_smolvla \
  --dataset.image_transforms.enable=true \
  --dataset.image_transforms.backend=gpu
```

5 集只用于验证链路；正式策略建议至少 50 条成功 episode。

## 11. 部署

固定使用 LeRobot remote-inference 的两段式部署。日常换 checkpoint 时只需要修改：

```text
deployment/config/server_nero_drag_joint16_rtc.yaml
```

日常操作固定通过控制机统一入口执行。修改
`deployment/config/robot_deploy.yaml` 后运行：

```bash
./deployment/scripts/robot_deploy.sh start
```

脚本会自动启动 GPU policy server、本地机器人栈和 WebApp。浏览器打开
`http://<控制机IP>:8080`，使用 **Inference -> Launch -> Run**。详细说明见
[WebApp 日常推理标准流程](24_webapp_inference_workflow.md)。

通常只改 `model.repo_or_path`；GPU、deployment 名、RTC 模式、执行频率、
16D 状态/动作和相机 schema 都在同一份 YAML 中。启动脚本会自动处理训练
checkpoint 把内部 32D 填充状态误写进 `config.json` 的兼容问题，不会修改源
checkpoint。

GPU 主机启动 policy server：

```bash
cd /home/zhiyuan/nero_duo_arm
./deployment/scripts/joint16_start_server.sh
```

看到 `Policy server ready: deployment=nero-drag-joint16-rtc` 后，在机器人控制机
建立 7447 SSH 隧道，并启动固定的 rollout 入口：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/joint16_run_nero_drag_rollout.sh
```

rollout 入口从同一份 server YAML 读取 deployment 名和 RTC 模式；当前任务指令固定为
`pick up the bottle and place it in the white box`。首次真机仍必须依次经过
`dry_run`、`ik_dry_run`、低速 `stream`。

## 12. 常见故障

- `no right joint feedback`：运行 `check_nero_feedback.sh can_right`。若出现
  `Failed to get firmware version`，右臂可能在 teaching/leader 模式；重启
  `drag_teach_start_local.sh` 会自动恢复。
- `no left gripper width`：当前没有左夹爪，bridge 必须设置
  `left_gripper_present:=false left_gripper_hold_width_m:=0.09`。
- 夹爪宽度异常：话题必须是米，例如 `0.00189`；出现几十或上百时重新编译
  `dual_nero_control`。
- 缺少 `base_0_rgb`：`rs-enumerate-devices -s` 必须包含 `263422075415`。
- OP3 不能手动硬掰：没有 torque-off/backdrive 接口，使用
  `drag_teach_gripper.sh` 控制并记录实际反馈。
