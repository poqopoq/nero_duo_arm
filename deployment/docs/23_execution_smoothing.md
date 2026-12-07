# 执行层参考平滑与安全限速

本文对应 VLA bridge 到 NERO 驱动的执行层优化，不改变模型输出。

## 当前链路

```text
policy 30 Hz target
  -> bimanual_vla_bridge reference shaper 150 Hz
  -> /left|right/control/joint_states
  -> NERO driver move_j
```

bridge 现在不再把 30 Hz 目标按 50 Hz 原样保持发布，而是：

1. 用 `action_time` 判断 action 是否已过期；过期 action 在下发运动前丢弃。
2. 把新目标从上一有效目标做 `reference_blend_sec` 交叉淡化。
3. 用带速度、加速度、jerk 限制的二阶参考整形器生成 150 Hz 连续命令。
4. 比较实测关节与当前参考；跟踪误差增大时自动降低参考速度。
5. Cartesian action 的 IK 使用上一次已接受命令作为下一次 warm start，减少分支跳变。

`max_joint_step_rad` 仍然保留，它是安全 envelope，不是平滑器。

## 关键参数

bridge 参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stream_command_rate_hz` | `150.0`（joint16 启动脚本） | 参考整形和命令发布频率 |
| `reference_shaper_enabled` | `true` | stream 模式启用参考整形 |
| `reference_velocity_limits` | `0.6` × 7 | 每个关节的参考速度上限，rad/s |
| `reference_acceleration_limits` | `1.0` × 7 | 每个关节的参考加速度上限，rad/s² |
| `reference_jerk_limits` | `40.0` × 7 | 每个关节的 jerk 上限，rad/s³ |
| `reference_blend_sec` | `0.02` | 新目标交叉淡化时间 |
| `tracking_error_slow_rad` | `0.10` | 超过该跟踪误差开始降速 |
| `tracking_error_high_rad` | `0.35` | 达到该误差时使用最低速度比例 |
| `tracking_error_min_velocity_scale` | `0.15` | 最低速度比例 |
| `tracking_error_filter_tau_sec` | `0.10` | 跟踪误差低通时间常数，抑制反馈噪声导致的降速抖动 |
| `reference_target_deadband_rad` | `0.001` | 忽略小于该幅度的目标抖动，同时允许慢漂移累积 |
| `action_stale_timeout_sec` | `0.25` | 超过该 action 年龄直接丢弃 |

驱动速度由 `JOINT16_DRIVER_SPEED_PERCENT` 控制，默认 40。OP3 CAN FD 的
物理量程由 `JOINT16_GRIPPER_MAX_M` 控制，默认 0.12 m；训练动作仍按其
0.0365--0.09 m 范围输出，bridge 会把 0.09 m 映射到物理 90 mm。

`joint16_start_local.sh` / `joint16_component.sh` 可通过环境变量覆盖：

```bash
export JOINT16_JOINT_VELOCITY_LIMITS=0.6,0.6,0.6,0.6,0.6,0.6,0.6
export JOINT16_JOINT_ACCELERATION_LIMITS=1.0,1.0,1.0,1.0,1.0,1.0,1.0
export JOINT16_REFERENCE_VELOCITY_LIMITS=0.6,0.6,0.6,0.6,0.6,0.6,0.6
export JOINT16_REFERENCE_ACCELERATION_LIMITS=1.0,1.0,1.0,1.0,1.0,1.0,1.0
export JOINT16_REFERENCE_JERK_LIMITS=40,40,40,40,40,40,40
export JOINT16_REFERENCE_DEADBAND_RAD=0.001
export JOINT16_TRACKING_ERROR_FILTER_TAU_SEC=0.10
export JOINT16_DRIVER_SPEED_PERCENT=40
export JOINT16_GRIPPER_MAX_M=0.12
```

驱动器启动时会调用：

- `set_joint_angle_vel_limits(...)`
- `set_joint_acc_limits(...)`

设置失败会阻止驱动节点继续启动，避免误以为限速已生效。

## 构建注意事项

ROS 2 Humble 的 `rosidl_adapter` 必须使用系统 Python 3.10。若 shell 中
`/home/work/miniforge3/bin` 排在前面，CMake 会选到 Python 3.14 并报
`ModuleNotFoundError: No module named 'em'`。使用：

```bash
cd /home/work/nero_duo_arm/ros2_ws
export PATH=/usr/bin:/bin:/opt/ros/humble/bin:$PATH
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to \
  agx_arm_ctrl dual_nero_control dual_nero_vla_bridge
source install/setup.bash
```

不要只使用 `--packages-select`；`agx_arm_ctrl` 和 `dual_nero_control` 依赖的
消息包尚未构建时，会在 0 秒检查 `package.sh` 后直接失败。

## 检查方法

先 dry-run 或把命令 topic 指到预览 topic，确认 150 Hz 发布：

```bash
ros2 topic hz /left/stream_preview
ros2 topic echo /left/stream_preview --field velocity
ros2 topic echo /right/stream_preview --field velocity
```

通过 bridge `ping` 查看参考状态：

```python
{
  'stream': {
    'reference_shaper_enabled': True,
    'reference_shaper_rate_hz': 150.0,
    'last_reference': {
      'tracking_error_rad': ...,
      'velocity_scale': ...,
      'filtered_tracking_error_rad': ...,
    },
    'command_timing': {
      'mean_gap_ms': ...,
      'jitter_ms': ...,
      'max_gap_ms': ...,
    }
  }
}
```

真机前至少检查：

- 首个参考位置接近当前关节位置，而不是直接跳到 action target。
- 参考速度和加速度不超过配置。
- 新 action 到来时参考位置连续。
- `tracking_error_rad` 增大时 `velocity_scale` 降低。
- `command_timing.jitter_ms` 和 `command_timing.max_gap_ms` 没有持续增大。
- 过期 action 返回 `accepted=false` 和 `stale=true`。

## 调参原则

- 先降低 `reference_acceleration_limits`，再降低 `reference_velocity_limits`。
- 不要用减小 `max_joint_step_rad` 代替加速度限制。
- `reference_blend_sec` 不宜过大；超过 action 周期会造成明显滞后。
- `reference_target_deadband_rad` 只在有明显指令噪声时增大；过大会丢失细微动作。
- `tracking_error_filter_tau_sec` 过大会让限速反应变慢，通常从 0.05--0.15 s 开始。
- 接触、抓取、释放阶段不要使用大窗口低通。
- 如果实际反馈长期跟不上参考，先检查 `speed_percent`、驱动版本和 CAN 负载，再调整跟踪误差阈值。
