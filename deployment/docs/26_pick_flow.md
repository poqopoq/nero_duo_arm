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
→ 视觉形变监督 + 力平台联合判断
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
tangent_noise_floor_n: 0.12
```

空载时切向原始值约有 `0.1 N`。流程先做六轴调零，再用切向死区消除残余偏置；
视觉力平台判断只看法向力，不会把 0.1 N 的切向空载值当作夹紧进展。

### 2.4 视觉形变监督

文件：

```text
ros2_ws/src/dual_nero_pick_flow/config/sam_detector.yaml
ros2_ws/src/dual_nero_pick_flow/config/pick_flow.yaml
```

SAM detector 在物体首次满足 `grasp_ready` 时即锁定并建立无载基线；
之后持续把当前 mask 的旋转不变几何与基线比较：

- short-side 收缩率：纸筒被夹扁时最直接的指标；
- aspect-ratio 增长：用于识别截面椭圆化；
- mask 面积变化：低权重辅助识别局部凹陷/压溃；
- confidence：mask 面积异常或轮廓缺失时降低，低置信度不触发。

默认采用“一次合格即开始夹取”模式，`detection_confirm_frames=1`、
`deformation_baseline_samples=1`。这减少了等待，但单帧基线更容易受 mask 抖动影响，
实机上应结合调试图像确认首帧确实框住目标。

默认阈值：

```yaml
deformation_warning_ratio: 0.03
deformation_stop_ratio: 0.06
deformation_confirm_frames: 2
deformation_minimum_confidence: 0.50
deformation_max_area_ratio: 0.15
```

mask 中心必须位于抓取区，且 mask 面积比例不得超过 `0.15`；覆盖桌面/背景的
异常大 mask 会标记为 `LOW_CONFIDENCE`，不会参与形变硬停机。

控制逻辑：

```text
形变 >= 6% 连续 2 帧
  -> 立即停止并保持当前位置
形变 >= 3% 连续 2 帧
  + 法向力在 0.8 s 窗口内跨度为 0 或很小
  + 夹爪 command_position 仍在推进
  -> 判定“力平台但形变继续”，停止并保持
```

法向力平台检测使用 `normal_force`，不使用切向力；默认要求至少 10 个样本、
法向力跨度不超过 `0.20 N`、斜率不超过 `0.15 N/s`，且夹爪命令推进至少 2 count。
该设计避免空载切向 0.1 N 残差造成误触发，也避免把正常稳定夹持直接判成异常。

注意：3%/6% 只是初始值，必须按纸筒直径、壁厚、材料和相机视角做压溃标定。
调参前可先看 `/pick_flow/object_detection` 里的 `shape` 和 `deformation` 字段。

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

默认使用远程 SAM2.1 tiny：

```text
start_sam_service=false
sam_endpoint=http://127.0.0.1:8765/segment
sam_backend=auto
sam_model_id=facebook/sam2.1-hiera-tiny
```

远程 SAM 服务由 `deployment/scripts/remote_sam.sh` 启动。默认在
`zhiyuan@10.10.10.45` 的 RTX 5060 上以 CUDA 运行 SAM2.1 tiny，并通过
SSH 隧道把服务映射到本机 `127.0.0.1:8765`，不会直接开放远程推理端口。
远端使用 `/home/zhiyuan/remote_sam/venv` 隔离环境，基础训练环境不被修改。

首次使用需保证控制机可免密 SSH 登录远端；当前控制机已配置公钥。
模型缓存已同步到远端，并通过 `HF_HUB_OFFLINE=1` 避免无网络时卡在下载。

启动远程 SAM：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/remote_sam.sh start
curl -s http://127.0.0.1:8765/health
```

停止远程 SAM：

```bash
./deployment/scripts/remote_sam.sh stop
```

查看状态：

```bash
./deployment/scripts/remote_sam.sh status
```

当前默认直接使用 CUDA。RTX 5060 上实测 SAM2.1 tiny 热身后服务端推理中位数
约 130 ms，端到端本机请求约 137 ms；因此检测配置提高到 5 Hz，并保留偶发
慢帧的余量。SAM2 会返回多个候选 mask，服务默认选择最小的有效 mask，避免
误选桌面或两侧夹爪整体。

常用覆盖：

```bash
REMOTE_SAM_DEVICE=cuda ./deployment/scripts/remote_sam.sh restart
REMOTE_SAM_HOST=zhiyuan@10.10.6.11 \
  REMOTE_SAM_PYTHON=/home/zhiyuan/miniforge3/envs/lerobot/bin/python \
  REMOTE_SAM_DEVICE=cpu ./deployment/scripts/remote_sam.sh start
```

如果需要在本地推理，停止远程隧道后显式启动本地 SAM：

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  side:=right dry_run:=false enable_motion:=true target_force_n:=4.0 \
  start_sam_service:=true
```

本地推理同样默认使用 `facebook/sam2.1-hiera-tiny`，默认分配 8 个
PyTorch 线程。本机 i5-14450HX 实测约 1.35 秒/帧；首次启动时 Hugging Face
会下载权重，之后使用本地缓存。若本机以后有可用 GPU，可显式传入
`sam_device:=cuda`，不要再依赖 launch 内部写死设备。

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

视觉形变状态：

```bash
ros2 topic echo /pick_flow/object_detection
ros2 service call /sam_object_detector/reset_deformation_baseline \
  std_srvs/srv/Trigger "{}"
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
