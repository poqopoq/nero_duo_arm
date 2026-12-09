# dual_nero_pick_flow

ROS 2 抓取编排包，负责预抓取、SAM 检测、自适应力控、HOLD、释放和力数据记录。
完整部署说明见：

```text
deployment/docs/26_pick_flow.md
deployment/docs/25_adaptive_grasp.md
```

## 组件

```text
pick_flow_node          流程状态机
sam_object_detector     SAM mask、深度和形变检测
dual_nero_adaptive_grasp 两指力控
remote_sam.sh           远端 SAM2 服务和 SSH 隧道
task_switch.sh          任务参数档统一启动入口
```

## 任务参数档

| 项目 | `current` | `paper_tube` |
|---|---:|---:|
| 目标力 | `4.0 N` | `0.20 N` |
| 接触阈值 | `0.10 N` | `0.10 N` |
| 最小力 | `0.12 N` | `0.12 N` |
| HOLD 判断 | 两指平均力 | 两指平均力 |
| 弱侧最小力 | `0.10 N` | `0.10 N` |
| 不对称度限制 | `0.75` | `0.75` |
| 力死区 | `0.03 N` | `0.03 N` |
| HOLD 稳定/失稳时间 | `0.20 / 0.30 s` | `0.20 / 0.30 s` |
| 切向残差死区 | `0.12 N` | `0.12 N` |
| 检测频率 | `5 Hz` | `5 Hz` |
| 深度门限 | `0.070 ± 0.015 m` | `0.070 ± 0.015 m` |
| SAM | 服务器 SAM2 | 服务器 SAM2 |
| 视觉形变监督 | 关闭 | 开启 |
| 运动/滑移自动加力 | 开启 | 关闭 |

两档使用相同的 `paper_tube` 预抓取关节位：

```text
[-0.059760, 0.466788, 0.091124, 1.911205,
 -0.059830, 0.047421, -0.798314]
```

参数文件：

```text
config/profiles/current/
config/profiles/paper_tube/
```

## 构建

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs dual_nero_adaptive_grasp dual_nero_pick_flow
source install/setup.bash
```

## 启动

先启动服务器 SAM2：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_sam.sh start
curl -s http://127.0.0.1:8765/health
```

启动任务：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  side:=right dry_run:=true enable_motion:=false
```

真机运行：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  side:=right dry_run:=false enable_motion:=true
```

切回通用任务：

```bash
./deployment/scripts/task_switch.sh current \
  side:=right dry_run:=true enable_motion:=false
```

切换任务前必须停止已有流程，并确认机械臂和夹爪静止。

## 目标力调整

目标力是显式 ROS 参数 `target_force_n`，默认值来自任务档，可在启动时覆盖：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  --target-force 0.25 side:=right dry_run:=true enable_motion:=false

# 等价写法
./deployment/scripts/task_switch.sh paper_tube \
  target_force_n:=0.25 side:=right dry_run:=true enable_motion:=false
```

运行时临时调整：

```bash
ros2 topic pub --once /right_adaptive_grasp/target_force_cmd \
  std_msgs/msg/Float32 "{data: 0.25}"
```

## SAM 检测契约

`sam_object_detector` 在 `/pick_flow/object_detection` 发布 JSON，主要字段：

```json
{
  "segmentation_source": "sam2",
  "detected": true,
  "in_grasp_zone": true,
  "confidence": 0.8,
  "bbox": [250, 180, 120, 100],
  "center_px": [310, 230],
  "depth_m": 0.071,
  "target_depth_m": 0.070,
  "depth_tolerance_m": 0.015,
  "depth_valid": true,
  "depth_in_range": true,
  "grasp_ready": true,
  "deformation": {
    "baseline_ready": true,
    "deformation_ratio": 0.012,
    "confidence": 0.94,
    "warning": false,
    "stop": false,
    "state": "NORMAL"
  }
}
```

只有 `grasp_ready=true` 才会启动夹取。`paper_tube` 还要求视觉形变基线有效；形变
硬限制会直接停止并保持当前位置。

## 运行接口

```bash
ros2 service call /dual_nero_pick_flow/run std_srvs/srv/Trigger "{}"
ros2 service call /dual_nero_pick_flow/continue std_srvs/srv/Trigger "{}"
ros2 service call /dual_nero_pick_flow/release std_srvs/srv/Trigger "{}"
ros2 service call /dual_nero_pick_flow/stop std_srvs/srv/Trigger "{}"
```

状态和结果：

```bash
ros2 topic echo /dual_nero_pick_flow/status
ros2 topic echo /dual_nero_pick_flow/result
```

`status` 和 `result` 均包含 `task_profile`、实际目标力和最终记录路径。
