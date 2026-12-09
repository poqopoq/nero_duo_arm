# 抓取流程与任务切换

本文是 `dual_nero_pick_flow` 的主文档，说明任务参数档、SAM 服务、启动流程、
运行接口和现场检查。力控算法细节见 `25_adaptive_grasp.md`。

## 1. 流程概览

`dual_nero_pick_flow` 是抓取编排层，不替代底层机械臂、相机、夹爪或力传感器驱动。
一次完整流程为：

```text
移动到预抓取位
→ 张开夹爪
→ 指尖力传感器调零
→ SAM + 深度检测
→ 原地闭合夹爪
→ 自适应力控
→ 进入 HOLD
→ 等待 release
→ 松开夹爪
→ DONE
```

主要组件：

```text
dual_nero_adaptive_grasp   两指力控和 HOLD 判定
sam_object_detector        SAM mask、深度门限和形变检测
dual_nero_pick_flow        流程状态机和力数据记录
remote_sam.sh              远端 SAM2 服务和 SSH 隧道
task_switch.sh             两套任务参数档的统一启动入口
```

状态顺序：

```text
WAIT_MOVE_SERVER
→ MOVE_PREGRASP
→ OPEN_GRIPPER
→ WAIT_OPEN_IDLE
→ TARE
→ WAIT_TARE_IDLE
→ WAIT_DETECTION
→ START_GRASP
→ WAIT_HOLD
→ HOLD
→ RELEASE_GRASP
→ WAIT_RELEASE_IDLE
→ DONE
```

## 2. 参数档

任务参数档位于：

```text
ros2_ws/src/dual_nero_pick_flow/config/profiles/paper_tube/
ros2_ws/src/dual_nero_pick_flow/config/profiles/current/
```

每套目录包含：

```text
adaptive_grasp.yaml
pick_flow.yaml
sam_detector.yaml
```

### 2.1 两档共同参数

以下参数在两档中保持一致：

| 参数 | 值 |
|---|---:|
| 预抓取关节位 | `paper_tube` 实测位姿 |
| 接触阈值 `contact_threshold_n` | `0.10 N` |
| 最小力 `minimum_force_n` | `0.12 N` |
| HOLD 判断 `hold_force_mode` | `mean`，两指平均法向力 |
| 弱侧最小力 `hold_min_weak_force_n` | `0.10 N` |
| 不对称度限制 `hold_max_asymmetry` | `0.75` |
| 不对称度硬限制 `hold_hard_asymmetry` | `0.90` |
| 力死区 `force_deadband_n` | `0.03 N` |
| HOLD 稳定时间 `hold_stable_time_sec` | `0.20 s` |
| HOLD 失稳时间 `hold_break_time_sec` | `0.30 s` |
| 空载切向残差死区 `tangent_noise_floor_n` | `0.12 N` |
| 检测频率 `max_rate_hz` | `5 Hz` |
| 深度门限 `target_depth_m` | `0.070 ± 0.015 m` |
| SAM 来源 | 服务器 SAM2 |

共同预抓取关节位：

```text
[-0.059760, 0.466788, 0.091124, 1.911205,
 -0.059830, 0.047421, -0.798314]
```

### 2.2 两档差异

| 参数 | `current` | `paper_tube` |
|---|---:|---:|
| 目标力 `target_force_n` | `4.0 N` | `0.20 N` |
| 机械臂运动加力 | 开启 | 关闭 |
| 滑移后自动加力 | 开启 | 关闭，仅保留滑移诊断 |
| 视觉形变监督 | 关闭 | 开启 |
| 形变无载基线要求 | 关闭 | 开启 |
| 检测确认帧数 | `2` | `1` |
| 自适应服务超时 | `15 s` | `30 s` |
| 检测层形变计算 | 关闭 | 开启 |

`paper_tube` 是默认参数档。`current` 保留较高的通用任务目标力，但使用与纸筒任务
相同的预抓取位、接触/HOLD 判定、检测频率和深度门限。

## 3. 快速启动

### 3.1 构建

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs \
  dual_nero_adaptive_grasp \
  dual_nero_pick_flow
source install/setup.bash
```

### 3.2 启动底层节点

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/robot_deploy.sh local
```

检查关键话题：

```bash
ros2 topic hz /right_gripper/tactile/a
ros2 topic hz /right_gripper/tactile/b
ros2 topic hz /camera_right_wrist/aligned_depth_to_color/image_raw
ros2 topic echo --once /right_gripper/position
```

### 3.3 启动服务器 SAM2

默认使用远程服务器推理，不启动本机 SAM 服务：

```text
start_sam_service=false
sam_endpoint=http://127.0.0.1:8765/segment
sam_backend=sam2
sam_model_id=facebook/sam2.1-hiera-tiny
```

远程 SAM 默认运行在 `zhiyuan@10.10.6.11` 的 RTX 4090 上，使用 CUDA，并通过 SSH
隧道映射到控制机 `127.0.0.1:8765`：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_sam.sh start
./deployment/scripts/remote_sam.sh status
curl -s http://127.0.0.1:8765/health
```

健康响应示例：

```json
{
  "ok": true,
  "backend": "sam2",
  "model_id": "facebook/sam2.1-hiera-tiny",
  "device": "cuda",
  "mask_selection": "smallest"
}
```

常用管理命令：

```bash
./deployment/scripts/remote_sam.sh restart
./deployment/scripts/remote_sam.sh stop
```

如需在本机启动 SAM，先停止远程隧道，再在 launch 中传入
`start_sam_service:=true`。本机默认使用 CPU、8 个 PyTorch 线程和同一模型。

### 3.4 启动任务

纸筒任务 真机/dry_run：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/task_switch.sh paper_tube \
  side:=right dry_run:=true enable_motion:=false
```

纸筒任务真机：

```bash
./deployment/scripts/task_switch.sh paper_tube \
  side:=right dry_run:=false enable_motion:=true
```

通用任务：

```bash
./deployment/scripts/task_switch.sh current \
  side:=right dry_run:=false enable_motion:=true
```

也可以直接使用 `ros2 launch`：

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  task_profile:=paper_tube side:=right dry_run:=true enable_motion:=false
```

## 4. 目标力显式调整

目标力由 ROS 参数 `target_force_n` 控制，默认值来自任务档：

```text
current:    4.0 N
paper_tube: 0.20 N
```

启动时覆盖，无需修改 YAML：

```bash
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

目标力必须满足：

```text
minimum_force_n <= target_force_n <= maximum_force_n
target_force_n > contact_threshold_n
```

实际生效值可通过 `/right_adaptive_grasp/diagnostics` 中的
`base_target_force` 和 `target_force` 查看。

运行中临时调整目标力：

```bash
ros2 topic pub --once /right_adaptive_grasp/target_force_cmd \
  std_msgs/msg/Float32 "{data: 0.25}"
```

## 5. 运行接口

开始流程：

```bash
ros2 service call /dual_nero_pick_flow/run std_srvs/srv/Trigger "{}"
```

如果配置了 `pause_after_calibration=true`，在 `CALIBRATED` 后继续：

```bash
ros2 service call /dual_nero_pick_flow/continue std_srvs/srv/Trigger "{}"
```

HOLD 后松开：

```bash
ros2 service call /dual_nero_pick_flow/release std_srvs/srv/Trigger "{}"
```

停止流程并保持夹紧：

```bash
ros2 service call /dual_nero_pick_flow/stop std_srvs/srv/Trigger "{}"
```

状态和结果：

```bash
ros2 topic echo /dual_nero_pick_flow/status
ros2 topic echo /dual_nero_pick_flow/result
ros2 topic echo /pick_flow/object_detection
```

`status` 和 `result` 都会包含当前 `task_profile`。检测 JSON 包含深度、几何形状和
形变监督字段。

## 6. 调试

双指力仪表盘：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/force_dashboard.sh right 8090
```

打开：

```text
http://<控制机IP>:8090/
```

检测调试图像：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/view_pick_detection.sh
```

自适应夹爪状态：

```bash
ros2 topic echo /right_adaptive_grasp/state
ros2 topic echo /right_adaptive_grasp/diagnostics
```

重置视觉形变基线：

```bash
ros2 service call /sam_object_detector/reset_deformation_baseline \
  std_srvs/srv/Trigger "{}"
```

## 7. 文件位置

力记录和结果：

```text
/home/work/nero_duo_arm/logs/pick_flow/
```

文件名：

```text
pick_right_YYYYMMDD_HHMMSS.csv
```

任务参数：

```text
ros2_ws/src/dual_nero_pick_flow/config/profiles/paper_tube/
ros2_ws/src/dual_nero_pick_flow/config/profiles/current/
```

相机外参：

```text
/home/work/nero_duo_arm/deployment/calibration_results/right_wrist_extrinsic.yaml
```

## 8. 切换与停止安全要求

切换任务前必须停止已有抓取流程，并确认机械臂、夹爪静止。不要在
`MOVE_PREGRASP`、`WAIT_HOLD` 或 `HOLD` 状态下直接重启参数档。如果已经夹住物体，
先执行安全释放或停止：

```bash
ros2 service call /dual_nero_pick_flow/release std_srvs/srv/Trigger "{}"
ros2 service call /dual_nero_pick_flow/stop std_srvs/srv/Trigger "{}"
```

停止所有部署节点并检查右夹爪：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/robot_deploy.sh stop --yes
./deployment/scripts/gripper.sh right status
```
