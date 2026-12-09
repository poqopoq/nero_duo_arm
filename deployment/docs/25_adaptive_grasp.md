# 自适应指尖力夹取

本文说明 `dual_nero_adaptive_grasp` 的力控逻辑、接口和调参方法。任务启动、SAM
服务和完整抓取流程见 `26_pick_flow.md`。

## 1. 作用

节点根据两指六轴力传感器和夹爪位置反馈，闭环控制 OmniPicker 3 夹爪：

```text
张开
→ 两指接触
→ 闭环加力
→ 达到 HOLD 条件
→ 保持夹紧
→ 等待 release/stop
```

节点不替代底层夹爪驱动。`dry_run=true` 时不发布运动命令；真机模式需要同时设置
`dry_run=false` 和 `enable_motion=true`。

## 2. 任务参数档

自适应节点由 `dual_nero_pick_flow` 启动时加载以下参数之一：

```text
ros2_ws/src/dual_nero_pick_flow/config/profiles/current/adaptive_grasp.yaml
ros2_ws/src/dual_nero_pick_flow/config/profiles/paper_tube/adaptive_grasp.yaml
```

### 2.1 两档共同参数

| 参数 | 值 |
|---|---:|
| `contact_threshold_n` | `0.10` |
| `minimum_force_n` | `0.12` |
| `hold_force_mode` | `mean` |
| `hold_min_weak_force_n` | `0.10` |
| `hold_max_asymmetry` | `0.75` |
| `hold_hard_asymmetry` | `0.90` |
| `force_deadband_n` | `0.03` |
| `hold_stable_time_sec` | `0.20` |
| `hold_break_time_sec` | `0.30` |
| `tangent_noise_floor_n` | `0.12` |
| `maximum_force_n` | `15.0` |

### 2.2 两档差异

| 参数 | `current` | `paper_tube` |
|---|---:|---:|
| `target_force_n` | `4.0` | `0.20` |
| `motion_force_boost_enabled` | `true` | `false` |
| `slip_force_boost_enabled` | `true` | `false` |

`current` 在机械臂运动和确认滑移时提高目标力。`paper_tube` 不自动加力，只保留
滑移诊断和过载保护。

## 3. HOLD 判定

HOLD 使用两指平均法向力作为控制量：

```text
hold_force = (normal_force_a + normal_force_b) / 2
```

进入 HOLD 需要同时满足：

```text
两指均达到 contact_threshold_n
较弱一侧力 >= hold_min_weak_force_n
不对称度 <= hold_max_asymmetry
abs(hold_force - target_force_n) <= force_deadband_n
上述条件持续 hold_stable_time_sec
```

HOLD 后，如果条件持续不满足 `hold_break_time_sec`，节点返回闭环加力或滑移处理。
不对称度超过硬限制时不会进入 HOLD。

## 4. 目标力参数

`target_force_n` 是显式可调参数。默认值来自任务档，也可以在启动时覆盖：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/task_switch.sh paper_tube \
  --target-force 0.25 \
  side:=right dry_run:=true enable_motion:=false
```

等价的 ROS launch 参数：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  target_force_n:=0.25 \
  side:=right dry_run:=true enable_motion:=false
```

运行时临时调整：

```bash
ros2 topic pub --once /right_adaptive_grasp/target_force_cmd \
  std_msgs/msg/Float32 "{data: 0.25}"
```

目标力必须大于接触阈值，并位于最小力和最大力之间。

## 5. 接口

输入：

```text
/<side>_gripper/tactile/a
/<side>_gripper/tactile/b
/<side>_gripper/position
/joint_states
```

输出：

```text
/<side>_gripper/position_cmd
/<side>_adaptive_grasp/state
/<side>_adaptive_grasp/diagnostics
/<side>_adaptive_grasp/normal_force
/<side>_adaptive_grasp/normal_force_a
/<side>_adaptive_grasp/normal_force_b
/<side>_adaptive_grasp/tangential_force
/<side>_adaptive_grasp/friction_ratio
/<side>_adaptive_grasp/target_force
```

服务：

```text
/<side>_adaptive_grasp/open
/<side>_adaptive_grasp/tare
/<side>_adaptive_grasp/start
/<side>_adaptive_grasp/stop
```

`stop` 只停止控制并保持当前位置，不主动张开夹爪。

## 6. 传感器映射

传感器输出顺序：

```text
[Fx, Fy, Fz, Mx, My, Mz]
```

前三个量为牛顿。当前使用三维向量投影：

```yaml
use_vector_projection: true
normal_vector_a: [0.0, 0.0, -1.0]
normal_vector_b: [0.0, 0.0, -1.0]
force_scale_a: 1.0
force_scale_b: 1.0
tangent_noise_floor_n: 0.12
```

机械轴定义为 `X=侧向`、`Y=夹爪根部到指尖`、`Z=指尖法向`。空载切向残差约
`0.1 N`，六轴调零后再通过 `tangent_noise_floor_n` 压制残余偏置。

## 7. 滑移与运动加力

滑移诊断综合使用：

- 每指摩擦比 `Ft/Fn`；
- 摩擦比快速上升；
- 切向力波动占法向力的比例；
- 法向力突然下降；
- 两指接触是否保持。

仅在 `current` 档启用自动加力：

```text
new_target = min(maximum_force_n,
                 max(old_target + slip_force_step_n,
                     measured_normal_force * slip_force_margin))
```

相关参数：

```yaml
slip_force_boost_enabled: true
slip_force_step_n: 0.50
slip_force_margin: 1.25
slip_guard_delay_sec: 0.20
slip_action_cooldown_sec: 0.40
```

`current` 还启用机械臂运动加力：

```yaml
motion_force_boost_enabled: true
motion_force_margin: 1.50
motion_boost_release_delay_sec: 0.50
```

`paper_tube` 将两项自动加力都设为 `false`，目标力只由 `target_force_n` 或
`target_force_cmd` 决定。

## 8. 保护

主要保护包括：

- `tangential_without_normal`：持续只有切向力、没有有效法向力；
- `single_side_contact`：单侧大力接触、另一侧无接触；
- `contact_lost`：HOLD 时接触丢失；
- `slip_unrecoverable`：目标达到最大值后仍持续滑移；
- `overforce`：测量力超过最大力加安全裕度；
- `tactile_timeout`：运动中力传感器数据超时。

接触面必须落在指尖有效传感区域。大面积物体通过外壳或软垫旁路传力时，法向读数
不可信，应先检查机械传力结构，不能只提高目标力。

## 9. 单独调试

只启动自适应节点时，可使用包内默认 YAML：

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch dual_nero_adaptive_grasp adaptive_grasp.launch.py \
  side:=right dry_run:=true enable_motion:=false target_force_n:=0.20
```

服务调试：

```bash
ros2 service call /right_adaptive_grasp/open std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/tare std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/start std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/stop std_srvs/srv/Trigger "{}"
```

## 10. 力可视化

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/force_dashboard.sh right 8090
```

打开：

```text
http://<控制机IP>:8090/
```

页面显示两指法向力、总法向力、切向力、目标力、摩擦比和最近 30 秒曲线。现场映射
为 `A=右指`、`B=左指`。

## 11. 现场整定顺序

1. 空载 10 秒调零，检查零点漂移、噪声和切向残差；
2. 先在 dry-run 中检查状态和力反馈；
3. 低速真机闭合，确认两指接触和弱侧力；
4. 根据物体刚度调整 `target_force_n`；
5. `paper_tube` 优先调整形变阈值，不要通过提高目标力掩盖压溃；
6. `current` 若运输滑移，再调整滑移加力或运动加力参数；
7. 达到最大力仍滑移时，检查接触面、传感器传力和物体表面，不要继续盲目加力。
