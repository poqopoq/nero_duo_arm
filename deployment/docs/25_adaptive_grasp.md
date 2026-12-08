# 自适应指尖力夹取

## 1. 当前策略

模块不再在线寻找理论最小夹持力。当前默认是稳定优先的无滑移模式：

```text
固定起始目标力 4.0 N
→ 两指接触后闭环加力
→ 确认发生滑移就增加目标力
→ 只增不减
→ 机械臂运动时自动增加运输裕度
→ 达到最大力仍滑移才报故障
```

适用目标：先保证不同物体能被稳定夹住；需要最小力或易变形物体控制时，再另行降低
`target_force_n` 并做专项标定。

## 2. 接口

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
```

服务：

```text
/<side>_adaptive_grasp/open
/<side>_adaptive_grasp/stop
/<side>_adaptive_grasp/tare
/<side>_adaptive_grasp/start
```

`stop` 只停止控制并保持当前位置，不会松开夹爪。

## 3. 默认配置

文件：

```text
ros2_ws/src/dual_nero_adaptive_grasp/config/adaptive_grasp.yaml
```

关键参数：

```yaml
control_rate_hz: 100.0
tare_samples: 1000              # 10 s 空载调零

use_vector_projection: true
normal_vector_a: [0.0, 0.0, -1.0]
normal_vector_b: [0.0, 0.0, -1.0]
force_scale_a: 1.0
force_scale_b: 1.0
# 空载切向原始值约 0.1 N；调零后再用死区压制残余偏置
tangent_noise_floor_n: 0.12

contact_threshold_n: 0.30
minimum_force_n: 0.40
target_force_n: 2.0
maximum_force_n: 15.0

hold_stable_time_sec: 1.50
hold_break_time_sec: 0.50
force_deadband_n: 1.00
```

传感器输出顺序：

```text
[Fx, Fy, Fz, Mx, My, Mz]
```

前三个量为牛顿。机械轴定义为：`X=侧向，Y=夹爪根部到指尖，Z=指尖法向`。两指
有效法向均为 `-Z`。向量模式直接使用 `normal_vector` 的方向，不再重复应用
`normal_sign`。

OP3 指尖传感器空载时切向原始值约 `0.1 N`。调零会先减掉六轴均值，随后
`tangent_noise_floor_n=0.12` 再把剩下的切向残差压到零，避免把空载偏置计入
摩擦比、切向单独接触保护和滑移判断。若更换传感器或安装姿态，应根据空载
10 秒数据的均值和标准差重新整定该值。

## 4. 部署

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs dual_nero_adaptive_grasp
source install/setup.bash
```

dry-run：

```bash
ros2 launch dual_nero_adaptive_grasp adaptive_grasp.launch.py \
  side:=right dry_run:=true enable_motion:=false target_force_n:=4.0
```

真机：

```bash
ros2 launch dual_nero_adaptive_grasp adaptive_grasp.launch.py \
  side:=right dry_run:=false enable_motion:=true target_force_n:=4.0
```

## 5. 单独调试

```bash
ros2 service call /right_adaptive_grasp/open std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/tare std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/start std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/stop std_srvs/srv/Trigger "{}"
```

运行中调整基础目标力：

```bash
ros2 topic pub --once /right_adaptive_grasp/target_force_cmd \
  std_msgs/msg/Float32 "{data: 2.5}"
```

## 6. 滑移检测和加力规则

滑移判据同时观察：

- 每指摩擦比 `Ft/Fn`；
- `Ft/Fn` 的快速上升；
- 切向力波动占法向力的比例；
- 法向力突然下降。

切向力波动使用窗口内 `std(Ft) / mean(Fn)`，不是相邻 1 ms 采样的微分，避免正常
传感器噪声被误判成持续滑移。高风险必须持续 `slip_guard_delay_sec=0.20` 且两指
都有接触，才确认滑移。

确认滑移后：

```text
new_target = min(maximum_force,
                 max(old_target + slip_force_step_n,
                     measured_normal_force * slip_force_margin))
```

默认每次增加 `0.5 N`，且目标至少为当前测得法向力的 `1.25` 倍。每次增加后，
必须先把夹爪实测力调到新目标附近，才允许下一次滑移加力，避免接触瞬间从
`2 N` 直接跳到 `7 N`、`11 N`。

```yaml
slip_force_step_n: 0.50
slip_force_margin: 1.25
slip_action_cooldown_sec: 0.40
slip_guard_delay_sec: 0.20
min_force_search_enabled: false
latch_search_after_slip: false
```

`min_force_search_enabled=false` 时目标力不会自动降低。

## 7. 运动运输裕度

节点订阅 `/joint_states`。机械臂关节速度超过阈值时：

```text
effective_target = base_target * motion_force_margin
```

默认基础目标 `4.0 N`，运动时有效目标为 `6.0 N`。机械臂停止并稳定 `0.5 s` 后
恢复基础目标。

```yaml
motion_force_boost_enabled: true
motion_joint_velocity_threshold_rad_s: 0.03
motion_force_margin: 1.50
motion_velocity_filter_tau_sec: 0.08
motion_boost_release_delay_sec: 0.50
```

运动加力不会修改基础目标；滑移加力才会提高基础目标。

## 8. 保护

- `tangential_without_normal`：持续只有切向力、没有有效法向力；
- `single_side_contact`：单侧大力接触、另一侧无接触并持续 `2.0 s`；
- `contact_lost`：HOLD 时两指接触丢失；
- `slip_unrecoverable`：目标已达到最大值但仍持续滑移；
- `overforce`：测量力超过最大力加安全裕度。

接触面必须落在指尖有效传感区域。大面积物体通过外壳或软垫旁路传力时，法向传感器
不会得到可信读数，此时应先改进机械传力结构，不能只提高目标力。

## 9. 实时力可视化

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/force_dashboard.sh right 8090
```

打开：

```text
http://<控制机IP>:8090/
```

页面显示两指法向力、总法向力、切向力、目标力、摩擦比和最近 30 秒曲线。当前现场
映射为 `A=右指`、`B=左指`。

## 10. 现场整定顺序

1. 先做空载 10 秒调零，确认零点漂移和噪声；
2. 静态夹持，若滑移则提高 `target_force_n`；
3. 机械臂运输，若运动时滑移则提高 `motion_force_margin`；
4. 若正常夹持频繁误报滑移，先检查 `slip_vibration_threshold` 和
   `slip_ratio_threshold`，不要直接关闭法向/单侧保护；
5. 达到最大力仍滑移时，应检查接触面、传感器传力和物体表面，而不是继续加力；
6. 若空载切向残差接近死区边缘，先看 `tangent_noise_floor_n` 和调零样本，
   不要通过降低法向接触阈值来“补偿”。

日志保存在：

```text
/home/work/nero_duo_arm/logs/pick_flow/
```
