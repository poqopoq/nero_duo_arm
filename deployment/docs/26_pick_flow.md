# 抓取流程

## 1. 当前完整流程

```text
启动节点
→ MoveIt 移动到预抓取位置
→ 机械臂保持不动
→ 夹爪张开
→ 指尖力传感器调零
→ OpenCV + 深度检测
→ 物体满足 grasp_ready
→ 原地闭合夹爪
→ 自适应力控
→ HOLD 持续夹紧
→ 等待 /dual_nero_pick_flow/release
→ 松开夹爪
→ DONE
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

## 2. 默认配置

### 2.1 流程

文件：

```text
ros2_ws/src/dual_nero_pick_flow/config/pick_flow.yaml
```

```yaml
move_to_pre_grasp: true
pause_after_calibration: false
require_detection: true
auto_release_after_hold: false
hold_duration_sec: 2.0
grasp_hold_timeout_sec: 45.0
```

`pre_grasp_joints` 必须改成现场实测的预抓取位。

2026-12-04 17:09:16 CST 从右臂 `/right/feedback/joint_states` 记录的候选位置
保存在 `pick_flow.yaml` 注释中，不参与自动流程。需要使用时再手动复制到
`pre_grasp_joints`：

```yaml
pre_grasp_joints:
  - -0.078853976
  - -0.157760311
  - 0.057944931
  - 2.135794312
  - 0.037018433
  - 0.067439522
  - 0.808680856
```

### 2.2 检测和深度

文件：

```text
ros2_ws/src/dual_nero_pick_flow/config/sam_detector.yaml
```

```yaml
target_depth_m: 0.12
depth_tolerance_m: 0.015
grasp_zone: [0.25, 0.25, 0.75, 0.75]
min_area_ratio: 0.005
```

SAM 提示点来自固定抓取区内、深度最接近 `target_depth_m` 的像素，不需要人工
点选。SAM 返回 mask 后，节点重新计算 mask 面积、中心、bbox 和 mask 内深度中值。

抓取条件：

```text
detected=true
in_grasp_zone=true
depth_valid=true
0.105 m <= depth_m <= 0.135 m
grasp_ready=true
```

腕部深度默认开启。

### 2.3 自适应夹爪

文件：

```text
ros2_ws/src/dual_nero_adaptive_grasp/config/adaptive_grasp.yaml
```

当前右指物理映射已确认：A 面为右指，B 面为左指。默认采用“固定起始力、滑移就加力、运动增加裕度、不自动降力”的稳定优先策略，起始目标力为 4.0 N。

传感器输出顺序：

```text
[Fx, Fy, Fz, Mx, My, Mz]
```

前三维为牛顿力。当前使用三维法向向量投影：

```yaml
use_vector_projection: true
normal_vector_a: [0.0, 0.0, -1.0]
normal_vector_b: [0.0, 0.0, -1.0]
force_scale_a: 1.0
force_scale_b: 1.0
```

## 3. 部署

### 3.1 启动底层节点

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/robot_deploy.sh local
```

检查：

```bash
ros2 topic hz /right_gripper/tactile/a
ros2 topic hz /right_gripper/tactile/b
ros2 topic hz /camera_right_wrist/aligned_depth_to_color/image_raw
ros2 topic echo --once /right_gripper/position
```

### 3.2 构建

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs \
  dual_nero_adaptive_grasp \
  dual_nero_pick_flow
source install/setup.bash
```

### 3.3 dry-run

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  side:=right dry_run:=true enable_motion:=false target_force_n:=4.0
```

### 3.4 真机

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  side:=right dry_run:=false enable_motion:=true target_force_n:=4.0
```

默认参数：

```text
start_sam_service=true
sam_python=/home/work/miniforge3/envs/lerobot/bin/python
sam_model_id=facebook/sam-vit-base
```

首次启动时 Hugging Face 会下载 SAM 权重。之后使用本地缓存。

SAM 服务健康检查：

```bash
curl -s http://127.0.0.1:8765/health
```

如果 SAM 服务已经在外部启动：

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  side:=right dry_run:=false enable_motion:=true target_force_n:=4.0 \
  start_sam_service:=false
```

## 4. 运行指令

开始流程：

```bash
ros2 service call /dual_nero_pick_flow/run \
  std_srvs/srv/Trigger "{}"
```

到 HOLD 后松开：

```bash
ros2 service call /dual_nero_pick_flow/release \
  std_srvs/srv/Trigger "{}"
```

停止流程并保持夹紧：

```bash
ros2 service call /dual_nero_pick_flow/stop \
  std_srvs/srv/Trigger "{}"
```

## 5. 调试命令

实时双指力仪表盘：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/force_dashboard.sh right 8090
```

打开：

```text
http://<控制机IP>:8090/
```

流程状态：

```bash
ros2 topic echo /dual_nero_pick_flow/status
```

检测结果：

```bash
ros2 topic echo /pick_flow/object_detection
```

调试图像：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/view_pick_detection.sh
```

自适应夹爪状态：

```bash
ros2 topic echo /right_adaptive_grasp/state
ros2 topic echo /right_adaptive_grasp/diagnostics
```

最终结果：

```bash
ros2 topic echo /dual_nero_pick_flow/result
```

## 6. 文件保存位置

力记录目录：

```text
/home/work/nero_duo_arm/logs/pick_flow/
```

文件名：

```text
pick_right_YYYYMMDD_HHMMSS.csv
```

指尖标定结果：

```text
/home/work/nero_duo_arm/deployment/calibration_results/
```

SAM 模型缓存：

```text
/home/work/.cache/huggingface/
```

摄像机外参：

```text
/home/work/nero_duo_arm/deployment/calibration_results/right_wrist_extrinsic.yaml
```

流程配置：

```text
ros2_ws/src/dual_nero_pick_flow/config/pick_flow.yaml
ros2_ws/src/dual_nero_pick_flow/config/sam_detector.yaml
ros2_ws/src/dual_nero_adaptive_grasp/config/adaptive_grasp.yaml
```
