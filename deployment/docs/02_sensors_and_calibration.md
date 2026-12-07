# 相机接入与标定

> 当前配置：三路 Color `640×480@30`，Depth 默认关闭。标定需在相机最终安装后执行。

## 0. 标定顺序

建议按以下顺序执行，前一步不通过就不要进入下一步：

1. 确认标定板参数（第 5 节）；
2. 检查三路相机、机器人 TF、夹爪反馈（第 6 节）；
3. 标定左右腕 D405 手眼外参（第 8 节）；
4. 如需固定场景相机，再标 D435 外参（第 7 节）；
5. 标定左右夹爪 TCP（第 10 节）；
6. 标定左右夹爪开度（第 11 节）；
7. 写入驱动/URDF/夹爪参数，重启并验收（第 9、10、11 节）。

任一 `CALIBRATION` 不是 `PASS`，或夹爪没有新鲜反馈时，不要发布结果或投入
自动抓取。

## 1. 安装

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/install_native_dependencies.sh
./deployment/scripts/install_realsense_udev.sh
```

已安装包：

```text
ros-humble-realsense2-camera
ros-humble-realsense2-description
ros-humble-realsense2-camera-msgs
ros-humble-librealsense2
v4l-utils
```

安装 udev 规则后重新插拔相机。

## 2. 设备与话题

| 角色 | 型号 | 序列号 | 话题前缀 |
| --- | --- | --- | --- |
| 场景 | D435 | `263422075415` | `/camera_scene` |
| 左腕 | D405 | `260522270991` | `/camera_left_wrist` |
| 右腕 | D405 | `261122272091` | `/camera_right_wrist` |

每路发布：

```text
/<role>/color/image_raw
/<role>/color/image_raw/compressed
/<role>/color/camera_info
/<role>/depth/image_rect_raw        # 默认关闭
/<role>/aligned_depth_to_color/image_raw  # 默认关闭
```

枚举和检查：

```bash
rs-enumerate-devices -s
./deployment/scripts/check_realsense.sh
```

## 3. 启动三路相机

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch dual_nero_cameras all_cameras.launch.py
```

检查 Color 和压缩流：

```bash
ros2 topic hz /camera_scene/color/image_raw
ros2 topic hz /camera_left_wrist/color/image_raw
ros2 topic hz /camera_right_wrist/color/image_raw
ros2 topic hz /camera_scene/color/image_raw/compressed
ros2 topic hz /camera_left_wrist/color/image_raw/compressed
ros2 topic hz /camera_right_wrist/color/image_raw/compressed
```

腕部 Depth 默认开启；需要关闭或单独调试时使用：

```bash
ros2 launch dual_nero_cameras all_cameras.launch.py enable_scene_depth:=true
ros2 launch dual_nero_cameras all_cameras.launch.py enable_wrist_depth:=true
```

### 3.1 内置自动曝光

三路相机默认开启 RealSense 内置 AE。D435 使用独立 RGB 传感器；D405 的彩色和
深度共用 Stereo Module，因此腕部 AE 参数会同时影响彩色亮度和深度质量。

推荐先使用以下配置：

```bash
ros2 launch dual_nero_cameras all_cameras.launch.py \
  enable_wrist_depth:=true \
  scene_auto_exposure:=true \
  scene_auto_exposure_priority:=false \
  scene_power_line_frequency:=1 \
  wrist_auto_exposure:=true \
  wrist_auto_exposure_limit_toggle:=true \
  wrist_auto_exposure_limit:=10000 \
  wrist_auto_gain_limit_toggle:=true \
  wrist_auto_gain_limit:=32 \
  wrist_power_line_frequency:=1
```

- `scene_auto_exposure_priority:=false` 保持 D435 固定帧率，避免 AE 动态改变 FPS。
- `*_power_line_frequency:=1` 对应 50 Hz 灯光；`0` 关闭，`2` 为 60 Hz，`3` 为自动。
- D405 的 `wrist_auto_exposure_limit` 单位是微秒，`10000` 即最大 10 ms。
- D405 的 `wrist_auto_gain_limit` 建议先保持 `32`；暗光下再逐级提高，避免噪声。
- 如果曝光/增益上限在运行时修改，需要重新启动相机流才会可靠生效。
- 如果 D435 反复出现 `The device has been disconnected`、`Device or resource
  busy` 或 `Permission denied`，先更换 USB 3.x 线/直连口并复查供电；此时
  AE 统计和画面结果都不可信。

当前驱动/固件下，D435 的 `rgb_camera.auto_exposure_roi` 会返回
`Invalid Value`；D405 的 `depth_module.auto_exposure_roi` 在三路并发时也会触发
`xioctl` 错误。因此 ROI 不进入稳定启动配置。需要目标区域测光时，改用手动曝光
或后续软件 AE。D435 的 RGB AE 上限也不在当前 `rgb_camera.*` 参数中；若 D435
仍过曝，应改用固定曝光或软件 AE。

检查参数是否被驱动接受：

```bash
ros2 param get /camera_scene rgb_camera.enable_auto_exposure --no-daemon
ros2 param get /camera_scene rgb_camera.auto_exposure_priority --no-daemon
ros2 param get /camera_left_wrist depth_module.enable_auto_exposure --no-daemon
ros2 param get /camera_left_wrist depth_module.auto_exposure_limit --no-daemon
ros2 param get /camera_left_wrist depth_module.auto_gain_limit --no-daemon
```

D405 开启 AE 时，`depth_module.exposure` 可能仍显示手动模式的默认值；以
`color/metadata` 或 `depth/metadata` 中的 `actual_exposure` 为准。本机已验证
`auto_exposure_limit=10000` 时 metadata 中的实际曝光约为 `9947 us`。

用压缩流统计亮度、分位数和裁剪比例：

```bash
cd /home/work/nero_duo_arm
./deployment/scripts/camera_ae_stats.py --duration 10
```

正常画面建议主体 `p50` 大致在 `80–160`，`p95` 不超过约 `240`，
高光裁剪比例尽量低于 `1%–2%`。统计只用于评估，不会修改相机参数。

如果打开 D405 深度后出现空洞、噪声或彩色变暗，优先放宽
`wrist_auto_exposure_limit` 到 `16000`，或关闭
`wrist_auto_exposure_limit_toggle` 后重新启动相机。

USB 要求：

- 优先使用 USB 3.x 直连，避免 USB2 Hub 或充电线。
- 三台同时运行时检查 `Incomplete video frame`、帧超时和 USB 带宽。
- D435 在 USB2 下必须关闭 Infra 流，否则 Depth 可能持续超时。

## 4. 标定包

```text
ros2_ws/src/dual_nero_calibration
```

可执行程序：

```text
capture_charuco      # 手动采集棋盘格/ChArUco 与 TF 数据
capture_chessboard   # capture_charuco 的兼容别名
capture_auto         # 腕部 eye-in-hand 自动走点
capture_eye_to_hand  # 夹持标定板、固定头部相机的自动走点
solve_extrinsics     # 求解固定、eye-in-hand、eye-to-hand 外参
publish_extrinsic    # 发布 static TF
```

RealSense 的 `camera_info` 已包含出厂内参；当前流程标定的是相机外参。
只有更换镜头、修改分辨率后内参明显漂移，或需要自定义内参时，才另外做
OpenCV 内参标定。

输出 TF：

| 相机 | Parent | Child |
| --- | --- | --- |
| D435 | `world` | `camera_scene_link` |
| 左腕 D405 | `left_tool0` | `camera_left_wrist_link` |
| 右腕 D405 | `right_tool0` | `camera_right_wrist_link` |

## 5. 标定板参数

现场标定板规格：`12×9`，方格边长为 `15 mm`，类型为普通棋盘格。

先确认 `12×9` 指的是“方格数”还是“OpenCV 内角点”：

| 12×9 的含义 | `pattern_cols` | `pattern_rows` | 说明 |
| --- | ---: | ---: | --- |
| 12×9 个棋盘方格 | `11` | `8` | 当前仓库默认值；内角点比方格少一行一列 |
| 12×9 个内角点 | `12` | `9` | 实际棋盘是 13×10 个方格 |

配置文件：`ros2_ws/src/dual_nero_calibration/config/calibration_board.yaml`。
当前内容按“12×9 个方格”配置：

```yaml
board:
  type: chessboard
  pattern_cols: 11
  pattern_rows: 8
  square_length_m: 0.015
```

启动采集节点时，日志必须能看到与实体板一致的尺寸，例如：

```text
Using chessboard inner corners (11, 8), square=0.0150 m
```

如果日志里的内角点数与实体板不一致，先改配置再采集；不要通过调阈值“强行”
检测。尺寸或角点数填错会直接造成尺度错误或位姿错误。

`type: chessboard` 使用 `pattern_cols` / `pattern_rows`；`type: charuco` 使用
`squares_x` / `squares_y` / `marker_length_m`。切换板型后必须重新采集，
不能混用旧样本。

## 6. 每次标定前的检查

所有标定命令都在同一个终端执行：

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 6.1 相机

三路相机必须都有图像。首次启动后才插上的相机不会被已启动的节点接管，
需要重启相机 launch：

```bash
rs-enumerate-devices -s
ros2 launch dual_nero_cameras all_cameras.launch.py
```

另一个终端检查：

```bash
ros2 topic hz /camera_scene/color/image_raw
ros2 topic hz /camera_left_wrist/color/image_raw
ros2 topic hz /camera_right_wrist/color/image_raw
```

正常应为约 `30 Hz`，且 `ros2 topic info -v <topic>` 的 Publisher count 为 1。

### 6.2 机器人 TF

腕部手眼标定必须有连续的工具链路：

```bash
ros2 run tf2_ros tf2_echo world left_link7
ros2 run tf2_ros tf2_echo world right_link7
```

两条命令都能持续输出变换后再开始采样。夹爪 TCP 标定也依赖这两个 TF。

如果报 `Invalid frame ID "world"`，说明 `robot_state_publisher` 没有启动，
通常是因为启动 Web 时用了 `start_moveit:=false`。标定前启动完整栈：

```bash
ros2 launch dual_nero_webapp webapp.launch.py \
  start_drivers:=true start_grippers:=false start_cameras:=true \
  start_moveit:=true moveit_dry_run:=true auto_enable:=false
```

`world` 由 `robot_state_publisher` 按 URDF 发布；`left_link7` / `right_link7`
还需要两侧驱动持续发布 `/joint_states`。如果只有 `world` 没有 `*_link7`，
检查 `/joint_states` 和驱动是否在线。

### 6.3 夹爪反馈

夹爪 TCP 和开度标定都要求原始位置反馈新鲜：

```bash
ros2 topic hz /left_gripper/position
ros2 topic hz /right_gripper/position
ros2 topic echo --once /left_gripper/status | grep -A1 feedback_position
ros2 topic echo --once /right_gripper/status | grep -A1 feedback_position
```

正常应为约 `20 Hz`，`feedback_position` 有数值，且
`feedback_fresh` 为 `true`。如果 `/position` 没有数据、`feedback_position`
为空或 `feedback_fresh=false`，先按 `17_gripper_can_diagnostics.md` 处理
CAN/串口/供电，不要继续做 TCP 或开度标定。

## 7. D435 头部相机 eye-to-hand 外参

头部 D435 固定，标定板夹持在右臂末端。机械臂自动走多个关节位姿，固定相机
同时观测标定板；求解器联合估计：

```text
world -> camera_scene_link    # 头部相机外参
right_tool0 -> board          # 板在夹爪中的刚体位姿，用于一致性检查
```

该方法不需要用 TCP 触碰板角，也不要求板在桌面固定。标定板必须夹紧，整个采集
过程中不能相对夹爪滑动。

### 7.1 安装与种子位姿

1. 将 `12×9`、`15 mm` 棋盘格刚性夹在右夹爪中，板面尽量正对头部相机；
2. 手动或 MoveIt 低速把右臂移到头部相机视野中央附近；
3. 棋盘格每格至少 `8 px`，正式采集建议 `12–15 px`，板四周留出足够余量；
4. 采集期间清空机械臂工作区，手放在急停附近，只允许一个运动控制源。

种子位姿不靠手工反解 7 个关节角。现场按图像指标选择：

```text
标定板完整入画，四周至少留 40-50 px
棋盘格单格 >= 8 px；正式采集建议 12-15 px
板中心尽量位于画面中央 1/3 区域
板下边缘与桌面之间保持可见间隙
```

如果当前位姿不满足，先用 WebApp/MoveIt 低速平移或转动腕部，观察
`/camera_scene/color/image_raw` 调整，不要让机械臂快速运动。

当前 `calibration_targets.yaml` 中 `scene` 已配置为：

```yaml
mode: eye_to_hand
base_frame: world
tool_frame: right_tool0
```

### 7.2 两阶段：粗模型 + 带板碰撞模型

头部相机标定建议临时使用 `1280×720@30`，单格像素数通常翻倍，PnP 姿态噪声会
明显降低。重启三路相机：

```bash
ros2 launch dual_nero_cameras all_cameras.launch.py \
  enable_wrist_depth:=true scene_color_profile:=1280,720,30
```

标定完成后恢复默认 `640×480@30` 即可，外参不依赖分辨率。

阶段 A：粗采集。当前板已完整入画但格子偏小时，用很小的关节步长采集 12 帧：

```bash
ros2 run dual_nero_calibration capture_eye_to_hand \
  --side right --samples 12 --execute \
  --max-joint-step-deg 5 \
  --max-tool-height-drop-m 0.02 \
  --max-tool-translation-m 0.12 \
  --candidate-factor 5 \
  --min-corner-gap-px 7.5
```

然后求解：

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera scene --session <粗采集目录> --report
```

无论粗结果为 `PASS` 还是 `WARN`，都会生成：

```text
deployment/calibration_results/scene_tool_board.yaml
```

该文件描述标定板相对 `right_tool0` 的刚体位姿。阶段 B 用它做两件事：

- 预测哪些关节位姿仍能让板完整入画；
- 将 12×9 棋盘格作为 attached collision box 注册到 MoveIt。

```bash
ros2 run dual_nero_calibration capture_eye_to_hand \
  --side right --samples 20 --execute \
  --max-joint-step-deg 15 \
  --max-tool-height-drop-m 0.03 \
  --max-tool-translation-m 0.20 \
  --candidate-factor 3 \
  --min-corner-gap-px 10 \
  --predictive-extrinsic /home/work/nero_duo_arm/deployment/calibration_results/scene_extrinsic.yaml \
  --predictive-tool-board /home/work/nero_duo_arm/deployment/calibration_results/scene_tool_board.yaml \
  --predictive-margin-px 20 \
  --predictive-min-gap-px 10 \
  --board-collision-yaml /home/work/nero_duo_arm/deployment/calibration_results/scene_tool_board.yaml \
  --board-box-padding-m 0.015
```

第一轮还没有 PASS 的 `scene_extrinsic.yaml` 时，`--predictive-extrinsic` 可指向
粗解生成的 `scene_extrinsic.<session>.warn.yaml`；它只用于预测视野，不会被发布。

### 7.3 先 dry-run

把 7.2 阶段 B 的命令去掉 `--execute`，即只让 MoveIt 规划。脚本会先检测当前
种子位姿；若提示：

```text
seed pose rejected: ...
```

先看后面的具体原因并调整夹持或种子位姿。dry-run 会打印每个候选关节增量和
规划结果，确认路径不穿过桌面、线缆或人体后再执行。

### 7.4 自动采集

确认 dry-run 后，在 7.2 阶段 B 的命令中保留 `--execute` 执行。运动全部通过
MoveIt `/move_action`，默认速度为 15%、加速度为 15%，并执行以下检查：

- 预测标定板仍完整入画，且单格像素数达到阈值；
- attached collision box 与桌面、机械臂和自身不发生碰撞；
- 图像时间戳对应 `world -> right_tool0` 可查；
- 棋盘格重投影 RMS 合格，且样本位姿不过于接近；
- 达到样本数后回到种子位姿。

输出目录：

```text
deployment/calibration_data/scene/eye_to_hand_auto_<timestamp>/
```

不要为了赶时间提高速度或把机械臂工作区留在无人监护状态。

### 7.5 求解与验收

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera scene \
  --session /home/work/nero_duo_arm/deployment/calibration_data/scene/eye_to_hand_auto_<timestamp> \
  --report --strict \
  --robust --robust-min-samples 10 --robust-iterations 1600 \
  --robust-inlier-mm 6.0 --robust-inlier-deg 0.9 \
  --min-inlier-fraction 0.6 --min-inlier-spread-deg 30
```

eye-to-hand 也支持 `--robust`。候选门限 `6 mm / 0.9 deg` 只用于找一致子集，
最终验收仍然是 `3 mm / 0.5 deg`。

结果写入：

```text
deployment/calibration_results/scene_extrinsic.yaml
```

`--report` 会额外打印每个样本的板位姿残差和 `TOOL_BOARD_*`。检查：

- `CALIBRATION PASS`；
- 平移一致性 RMS `< 3 mm`，旋转一致性 RMS `< 0.5 deg`；
- 各样本板残差没有明显离群；
- `TOOL_BOARD_TRANSLATION / RPY` 与夹持安装方式大致相符；
- 两次独立采集的 `COMPARE_TRANSLATION_DIFF_MM <= 3 mm`、
  `COMPARE_ROTATION_DIFF_DEG <= 0.3 deg`。

建议至少采集 3 批独立会话并合并求解。把各批 `sample_*.npz` 依次链接或复制到一个
新目录后运行同一 robust 命令，可提高一致性。现场已验证 60 帧合并时得到
`40/60` 内点、`2.63 mm / 0.456 deg`、`CALIBRATION PASS`。

若板在夹爪中滑动，`TOOL_BOARD_*` 会跨样本漂移，表现为板残差变大。此时应先
改善夹持刚性并重新采集，不要放宽阈值。

### 7.6 发布

```bash
ros2 launch dual_nero_calibration publish_extrinsic.launch.py \
  yaml_files:="/home/work/nero_duo_arm/deployment/calibration_results/scene_extrinsic.yaml"
```

验收：

```bash
ros2 run tf2_ros tf2_echo world camera_scene_link
ros2 run tf2_ros tf2_echo world camera_scene_color_optical_frame
```

## 8. 腕部 D405 手眼标定

腕部相机是 eye-in-hand：标定板固定不动，机械臂带动相机改变位姿。标定板
在世界中的精确位置不参与求解，但仍必须夹紧，并在采集期间保持不动。

### 8.1 采集

先标左侧：

```bash
ros2 launch dual_nero_calibration capture.launch.py \
  camera:=left_wrist samples:=20
```

人工或通过 MoveIt 低速移动左臂，在每个位姿停稳，让标定板完整出现在画面中。
采集节点要求相邻位姿满足以下至少一项：

```text
平移 >= 2 cm
旋转 >= 2 deg
```

采集节点还会逐帧检查检测质量，不合格的帧不会保存：

```text
相邻角点最小间距 >= 2 px
该帧 solvePnP 重投影 RMS <= 1.0 px
```

如果日志反复出现
`board rejected: adjacent corners too close` 或
`board rejected: reprojection RMS ...`，说明板太小、太远、反光或运动模糊，
应把板移近并调整光照，而不是放宽阈值。建议棋盘格在画面中的单个方格边长
至少约 15–20 px，并让标定板占据画面的较大区域。

建议至少 15 个有效样本，并覆盖多个方向的旋转；不要只平移。每个位姿停稳后等
日志出现 `captured N/20`，再移动到下一个位姿。达到样本数后节点自动退出。

右臂重复：

```bash
ros2 launch dual_nero_calibration capture.launch.py \
  camera:=right_wrist samples:=20
```

### 8.1.1 从 ROS 2 bag 离线自动选帧

如果不想在现场实时采集，可以先录 bag，再离线自动挑选合格且姿态分散的帧：

```bash
ros2 bag record -o right_wrist_calib \
  /camera_right_wrist/color/image_raw \
  /camera_right_wrist/color/camera_info \
  /tf /tf_static
```

录制期间保持标定板固定，低速移动机械臂，覆盖平移和多个旋转方向。录完后：

```bash
ros2 run dual_nero_calibration extract_from_bag \
  --camera right_wrist \
  --bag /home/work/right_wrist_calib \
  --samples 20 \
  --strict
```

工具会逐帧检测棋盘格，执行与实时采集相同的质量门限，然后按机器人位姿做
最远点采样，优先选择重投影误差低且旋转/平移差异大的帧。默认输出到
`deployment/calibration_data/right_wrist/bag_<bag名>_<时间戳>/`，目录结构与
实时采集完全一致，可以直接交给 `solve_extrinsics`。

bag 很大时可加 `--stride 2` 隔帧检查。若 bag 的话题或 TF 做过重映射：

```bash
--image-topic /实际图像话题 \
--info-topic /实际CameraInfo话题 \
--tf-topic /实际TF话题
```

注意：普通 mp4/avi 只有图像，没有机器人 `world -> tool0` 和
`camera_link -> optical` 的 TF，不能用于腕部手眼外参求解。要离线标定腕部
相机，必须录制同时包含图像、CameraInfo 和 `/tf` 的 ROS 2 bag。

### 8.1.2 手动逐帧采集

如果希望完全手动控制，每次把机械臂调好、停稳后再记录一帧：

```bash
ros2 run dual_nero_calibration capture_manual \
  --camera right_wrist \
  --samples 20
```

终端操作：

```text
Enter  记录当前帧
s      显示当前棋盘格检测和机器人运动状态
d      删除上一帧记录
q      结束并写入 metadata.yaml
```

记录前至少停稳约 0.3 s。节点会检查最近 0.3 s 的机器人运动，默认要求
平移 `< 1 mm`、旋转 `< 0.2 deg`，同时要求该帧重投影 RMS `<= 1.0 px`。
不满足时不会保存，并会打印具体原因。停止时间或阈值可通过
`--max-stationary-translation-mm`、`--max-stationary-rotation-deg` 调整，
但不要为了让运动中的帧通过而放宽。

记录时还会拦住"换了个姿态但几乎没动"的帧：与已有样本相比，旋转
`< 3 deg` 且平移 `< 10 mm` 的位姿会被拒绝，并提示要再多动一点。
这两个门限用 `--min-pose-rotation-deg`、`--min-pose-translation-mm` 调整；
确实需要保留近似位姿时加 `--allow-near-duplicate`。状态行里的
`spread=NN.Ndeg` 是当前已记录样本之间的最大姿态夹角，用来判断旋转覆盖够不够
（求解门槛是 `>= 10 deg`，实际建议做到 40 deg 以上）。

也可以在另一个终端用 service 触发单帧记录：

```bash
ros2 service call /capture_manual/capture std_srvs/srv/Trigger
```

输出目录为 `deployment/calibration_data/<camera>/manual_<时间戳>/`，格式与
自动采集一致。结束后按 8.2 节求解该目录。

### 8.1.3 自动走点采集（可选）

默认仍用手动逐帧采集；这一节只是不想一直手动摆位时的可选项。

`capture_auto` 会自己挑 20 个位姿并驱动机械臂走点，运动全部经过现有的
`/dual_arm_controller/follow_joint_trajectory`（MoveIt 轨迹桥），不绕过门禁、
限位和 settle 逻辑。

先只规划、不动机械臂，确认位姿合理：

```bash
ros2 run dual_nero_calibration capture_auto \
  --camera right_wrist \
  --samples 20
```

输出会列出每个位姿相对当前姿态的关节增量（度）和视野判定。确认后加
`--execute` 真正走点：

```bash
ros2 run dual_nero_calibration capture_auto \
  --camera right_wrist \
  --samples 20 \
  --execute
```

流程：

1. 在当前位姿拍一帧作为种子，得到标定板在 `world` 中的位置；
2. 用 URDF 正运动学在关节空间采样周边位姿，丢掉标定板会出画、太远/太近、
   倾角过大或离关节限位太近的候选；
3. 按姿态最远点采样选出 19 个（连同种子共 20 个）；
4. 逐个发送单点轨迹，停稳后检测棋盘格并保存：

```text
<session>/sample_0000.npz           角点 + 位姿，供 solve_extrinsics 使用
<session>/sample_0000.png           原始图像
<session>/sample_0000_detected.png  画出角点的图像
<session>/metadata.yaml
```

输出目录为 `deployment/calibration_data/<camera>/auto_<时间戳>/`，之后按 8.2
节求解。`--no-save-images` 可以只存 npz。

安全与自检：

- 默认关节速度 `0.35 rad/s`、单步关节增量上限 `22 deg`、关节限位留 4 deg；
  `--joint-speed-rad-s`、`--max-joint-step-deg`、`--limit-margin-deg` 可调。
- 采图前要求最近 `0.3 s` 的运动小于 `1 mm / 0.2 deg`，并连续保持
  `--stable-hold-sec`（默认 1 秒）后才允许采集；不要只依赖单次瞬时判断。
- 必须有人现场监护；Ctrl-C 会取消当前轨迹目标。
- 启动时比较 URDF 正运动学与 `world -> tool0` 的 TF，差超过 10 mm / 1 deg
  直接退出，提示描述文件的 xacro 参数不一致。
- 轨迹返回成功但关节没到位（例如轨迹桥在 `dry_run`）会报错并停止，避免录到
  一组完全相同的位姿。
- 单个位姿检测失败只跳过该位姿，不中断整批。

规划需要一个近似的 `tool0 -> camera_link` 外参来预测视野，按以下顺序取：
已发布的 TF、`--extrinsic` 指定的 YAML、`calibration_results/` 里最新的
`<camera>_extrinsic*.yaml`。这个外参只用于预测画面，不参与最终求解。

### 8.2 求解

左侧：

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera left_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/left_wrist/<timestamp> \
  --strict
```

右侧：

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera right_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<timestamp> \
  --strict
```

默认使用 OpenCV `PARK`。需要对比时可加：

```bash
--method TSAI|HORAUD|ANDREFF|DANIILIDIS
```

同一个批次内不要修改标定板参数或相机分辨率。

如果求解出现下面这类结果：

```text
TRANSLATION_RMS_M 0.157267397
ROTATION_RMS_DEG 16.165526
REPROJECTION_RMS_PX 5.550098
```

这不是“阈值太严”，而是角点数据已经损坏。该批次必须整体废弃并重新采集，
不要在旧目录上删几个样本后继续求解，也不要为了 `PASS` 调大阈值。旧版采集
脚本曾在 `findChessboardCornersSB` 之后又做固定 `11×11` 的 `cornerSubPix`，
当方格在画面中只有约 7–16 px 时会把角点吸附到相邻角点，造成相邻角点几乎
重合。修复后的采集脚本会直接使用 SB 的亚像素结果，并在保存前拒绝这类帧。

如果重投影和单帧重复性都很好，一致性却稳定卡在几毫米到 1 度：

```text
TRANSLATION_RMS_M 0.009386867
ROTATION_RMS_DEG 0.935808
REPROJECTION_RMS_PX 0.100039
CHECK translation_rms FAIL
CHECK rotation_rms FAIL
```

先加 `--report` 看逐帧残差：

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera right_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<timestamp> \
  --report
```

输出中的 `ratio = 平移残差 / (旋转残差 x 板距)`。`ratio` 中位数接近 1 时，
残差是**姿态误差**（上例约 0.94 deg），平移只是它乘以板距的结果，与角点、
焦距、标定板尺寸无关。这种情况继续调检测参数或加样本没有用，问题在机械链：

- 机械臂关节零点或绝对定位精度；
- 相机支架、夹爪连接、线缆在跨姿态时的柔性变形；
- 采集期间标定板被碰动。

判别方法：让机械臂从**不同方向**回到同一个标称位姿，每个位姿停稳后连续记录
2-3 帧（用 8.1.2 节的 `capture_manual`），再带 `--report` 求解。报告里的
`same-pose repeatability` 会自动把这些帧分组，分别给出 `T_base_tool` 和
`T_cam_board` 的重复性：

```text
same-pose repeatability:
  samples [0, 1, 2]: T_base_tool 1.850 mm / 0.210 deg, T_cam_board 0.060 mm / 0.010 deg
```

- `T_base_tool` 已差到毫米级 / 0.2 deg 以上 → 机械臂重复定位或绝对精度问题；
- `T_base_tool` 基本不变、`T_cam_board` 变化明显 → 相机支架或标定板移动。

### 8.2.1 多采几批并筛选一致帧

可以多采一些再筛，但不能按“单帧残差最小”逐帧挑：那样会偏向某一小簇视角，
残差看起来很好，外参仍然不可重复。`--robust` 的做法是寻找**最大的自洽子集**：
每轮抽 8 帧求一次外参，再统计整批中有多少帧支持同一个结果，最后只在这些
一致帧上重新求解。它不会放宽 `--max-*` 验收阈值。

建议每批采 30–40 帧，采 2–3 批独立会话。批次之间可以重新摆机械臂，
但不要碰相机支架和标定板：

```bash
ros2 run dual_nero_calibration capture_manual \
  --camera right_wrist \
  --samples 35

ros2 run dual_nero_calibration solve_extrinsics \
  --camera right_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<session_a> \
  --robust --report --strict
```

再拿另一批做独立复核：

```bash
ros2 run dual_nero_calibration solve_extrinsics \
  --camera right_wrist \
  --session /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<session_b> \
  --robust --compare /home/work/nero_duo_arm/deployment/calibration_data/right_wrist/<session_a> \
  --strict
```

关注这些输出：

- `INLIERS 24/35 (69%)`：一致帧比例，建议 `>= 60%`；
- `INLIER_SPREAD_DEG`：一致帧的旋转跨度，建议 `>= 30 deg`；
- `COMPETING_FRAMES`：剩余帧还能被另一个外参解释的数量，`> 0` 说明批次内
  存在竞争模型，不能当作已经收敛；
- `COMPARE_TRANSLATION_DIFF_MM` / `COMPARE_ROTATION_DIFF_DEG`：两批独立数据
  给出的外参差异，建议分别 `<= 3 mm`、`<= 0.3 deg`。

如果 `--robust` 输出 `no consistent subset`，或者两批差异仍接近单批自身的
残差（当前右腕就是这样），说明外参没有可重复性。此时筛帧解决不了问题，
必须回到机械侧排查：支架刚性、相机是否松动、机械臂绝对精度或标定板是否移动。

机械一致性修好之前，任何算法都无法把外参压到 3 mm / 0.5 deg 以内，也不要靠
放宽 `--max-*` 换一个 `PASS`。

## 9. 相机标定验收与发布

`solve_extrinsics` 会输出逐项检查和总状态。验收阈值：

```text
样本数:           >= 6
旋转跨度:         >= 10 deg
平移一致性 RMS:   < 3 mm
旋转一致性 RMS:   < 0.5 deg
重投影 RMS:       < 1.0 px
```

加 `--strict` 后任一项失败会返回非零退出码。只有输出
`CALIBRATION PASS` 才继续发布。

未通过时结果不会覆盖已发布的外参，而是写到
`deployment/calibration_results/<camera>_extrinsic.<session>.warn.yaml`，并在 YAML 中
记录 `status: WARN` 和 `failed_checks`。`publish_extrinsic` 默认拒绝发布
`status` 不是 `PASS` 的文件；只在排查问题时临时加 `allow_degraded:=true`：

```bash
ros2 launch dual_nero_calibration publish_extrinsic.launch.py \
  yaml_files:="/home/work/nero_duo_arm/deployment/calibration_results/right_wrist_extrinsic.<session>.warn.yaml" \
  allow_degraded:=true
```

发布三路外参前，先停止已有同名 static TF 发布节点，避免重复 TF：

```bash
ros2 launch dual_nero_calibration publish_extrinsic.launch.py \
  yaml_files:="/home/work/nero_duo_arm/deployment/calibration_results/scene_extrinsic.yaml,/home/work/nero_duo_arm/deployment/calibration_results/left_wrist_extrinsic.yaml,/home/work/nero_duo_arm/deployment/calibration_results/right_wrist_extrinsic.yaml"
```

如果只标了腕部相机，只传对应两个文件。检查 TF：

```bash
ros2 run tf2_ros tf2_echo world camera_scene_link
ros2 run tf2_ros tf2_echo left_tool0 camera_left_wrist_link
ros2 run tf2_ros tf2_echo right_tool0 camera_right_wrist_link
```

## 10. 夹爪实物 TCP 标定

夹爪 TCP 标定与相机标定相互独立。工具只读 TF，不控制机械臂；机械臂必须由
人工或 MoveIt 低速移动，并全程有人监护。

### 10.1 准备枢轴点

选一个代表最终抓取点的固定枢轴：

- 直接用闭合后的指爪尖；或
- 在两指之间夹一根刚性指针，标定后从结果中扣除指针长度。

确认工具链路：

```bash
ros2 run tf2_ros tf2_echo world right_link7
```

### 10.1.1 拖动示教采集（NERO v1.12 及以上）

驱动为 NERO 提供 `/set_freedrive` 服务，用于进入和退出零力拖动模式。进入
前必须使能电机并关闭外部控制门；进入后驱动会拒绝所有轨迹和直接运动命令。
退出时驱动会切回受控模式，并把退出瞬间的关节角作为保持目标。

右臂示例：

```bash
ros2 service call /right/control_enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /right/enable_agx_arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: true}"
```

此时可手扶机械臂调整姿态。确认针尖对准固定针后停止施力，再退出拖动：

```bash
ros2 service call /right/set_freedrive std_srvs/srv/SetBool "{data: false}"
```

等待机械臂稳定后采样。稳定窗口内不要继续碰机械臂或针。状态可检查：

```bash
ros2 topic echo --once /right/feedback/freedrive_active
ros2 topic echo --once /right/feedback/arm_status
```

NERO v1.21 实测状态：

| 状态 | `ctrl_mode` | SDK 普通反馈 | SDK leader 反馈 | ROS `/feedback/joint_states` |
| --- | ---: | ---: | ---: | --- |
| 受控/follower | `6` | 约 `200 Hz` | `0 Hz` | 普通反馈 |
| 拖动/leader | `1` | `0 Hz` | 约 `200 Hz` | 自动转发 leader 反馈 |

不能只根据 `ctrl_mode` 判断拖动状态，应以
`/feedback/freedrive_active` 和两路底层关节反馈是否新鲜为准。

安全要求：

- 同一时间只允许一个 CAN 控制源，禁止同时运行厂商 Web/SDK 和 ROS 驱动；
- 拖动期间禁止 MoveIt、轨迹桥或其他节点发送运动命令；
- 退出拖动后确认关节角保持稳定，再松手或采样；
- 急停时会先退出 freedrive、恢复受控模式并保持当前关节角；
- `leader` 模式下不要直接失能电机，必须先退出 freedrive。

### 10.2 采集与求解

```bash
ros2 run dual_nero_calibration calibrate_gripper_tcp \
  --side right --samples 12 --strict
```

每个位姿让枢轴点保持不动，只改变工具姿态；按 Enter 采样。脚本会：

- 拒绝与所有已采姿态旋转差小于 `5 deg` 的样本；
- 要求总旋转跨度至少 `15 deg`；
- 检查枢轴 RMS `< 2 mm`、条件数 `< 1e5`。

无弹簧平衡器时建议使用稳定窗口自动采样。退出 freedrive 并松手后，脚本只在
姿态稳定且 `freedrive_active=false` 时自动记录一个姿态：

```bash
ros2 run dual_nero_calibration calibrate_gripper_tcp \
  --side right --samples 12 --strict --auto-stable \
  --settle-sec 0.8 --stable-window-sec 0.8 \
  --min-stable-samples 20 \
  --max-pos-std-mm 0.1 --max-pos-span-mm 0.3 \
  --max-rot-std-deg 0.05
```

自动模式会等待新的稳定姿态；同一姿态不会重复计数。每次应先用 freedrive
粗对针，退出并保持后完全松手，等脚本打印 `captured` 后再移动到下一姿态。
如果没有 `feedback/freedrive_active` 发布者，可临时追加
`--ignore-freedrive-state`，但不建议在正式采样中使用。

左侧把 `right` 改为 `left`。左右必须分别标定，不能互相复制。

输出文件：

```text
deployment/calibration_results/gripper_tcp_right.yaml
deployment/calibration_results/gripper_tcp_left.yaml
```

终端同时打印：

```text
DRIVER_TCP_OFFSET [...]
URDF_ARGS {'right_tcp_x': ..., 'right_tcp_y': ..., 'right_tcp_z': ...}
CALIBRATION PASS
```

### 10.3 写入驱动和 URDF

将 `DRIVER_TCP_OFFSET` 同步到：

```text
ros2_ws/src/dual_nero_control/launch/dual_nero_drivers.launch.py
  DEFAULT_TCP_OFFSET
```

将 `URDF_ARGS` 中的三个值同步到：

```text
ros2_ws/src/dual_nero_description/urdf/two_nero_tabletop.urdf.xacro
  <side>_tcp_x / <side>_tcp_y / <side>_tcp_z
```

两处必须使用同一组标定结果。修改后重新编译并重启驱动、MoveIt 和 Web：

```bash
cd /home/work/nero_duo_arm/ros2_ws
colcon build --symlink-install \
  --packages-select dual_nero_control dual_nero_description \
  dual_nero_moveit_config dual_nero_webapp
source install/setup.bash
```

然后运行只读一致性检查：

```bash
/usr/bin/python3 deployment/scripts/check_tcp_contract.py
```

驱动 `tcp_pose` 与 MoveIt `*_tcp_link` 的误差应接近 0；否则不要用于自动抓取。

## 11. 夹爪开度标定

开度标定只修正 `/<side>_gripper/width` 的毫米映射，不改变 CAN 原始位置
`0..1000` 的含义。开始前必须确认 `/<side>_gripper/position` 为约 `20 Hz`，
且 `feedback_fresh=true`。

### 11.1 测量

以右侧为例，先以只允许运动、但启动时不使能的方式启动驱动：

```bash
ros2 launch dual_nero_control right_gripper.launch.py \
  allow_motion:=true enable_motor:=false
```

使能后低速移动到多个位置，每次等 `/position` 稳定，再用卡尺测量两指腹之间的
实际开口：

```bash
ros2 service call /right_gripper/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /right_gripper/position_cmd std_msgs/msg/Int32 "{data: 0}"
ros2 topic echo --once /right_gripper/position
```

再依次测试 `250`、`500`、`750`、`1000` 等位置。建议至少 4 组，且覆盖
工作区间；不要只取两个相邻点。

记录成：

```text
RAW_POSITION=OPENING_MM
```

### 11.2 拟合

```bash
ros2 run dual_nero_calibration calibrate_gripper_opening \
  --side right \
  --measurement 0=OPENING_MM \
  --measurement 250=OPENING_MM \
  --measurement 500=OPENING_MM \
  --measurement 750=OPENING_MM
```

上面的数字只是格式示例，必须替换成本次卡尺实测值。输出文件：

```text
deployment/calibration_results/gripper_opening_right.yaml
```

终端会打印斜率、截距、`opening_min_mm`、`opening_max_mm` 和拟合残差。
`FIT_RMS_MM > 1` 时不要直接使用线性结果，先检查指爪松动、零位变化或机械
非线性，必要时分段标定。

### 11.3 写入夹爪节点

把输出 YAML 的 `node_parameters` 四个参数写入对应夹爪节点的 `parameters`：

```text
position_min
position_max
opening_min_mm
opening_max_mm
```

当前 `right_gripper.launch.py` / `left_gripper.launch.py` 没有把这四项暴露成
launch 参数，需要直接在该侧 launch 的 `parameters` 字典中增加，或使用现场
参数 YAML 文件。修改后重启节点。

标定完成后回张开位并失能：

```bash
ros2 topic pub --once /right_gripper/position_cmd std_msgs/msg/Int32 "{data: 0}"
ros2 service call /right_gripper/enable std_srvs/srv/SetBool "{data: false}"
```

## 12. 常见失败

| 现象 | 检查 |
| --- | --- |
| `No sample_*.npz files` | `--session` 是否指到本次时间戳目录 |
| 一直采集不到样本 | 相机话题是否有帧、标定板是否完整、`CameraInfo` 是否到达 |
| 日志出现 `board rejected: adjacent corners too close` | 板太远/太小或模糊；移近标定板，单格投影建议 >= 15–20 px |
| 日志出现 `board rejected: reprojection RMS ...` | 该帧角点质量差；改善光照/反光/运动模糊，不要调大阈值 |
| 日志内角点数与实体板不一致 | `pattern_cols` / `pattern_rows` 是否按方格数减一 |
| `Invalid frame ID "world"` | 未启动 `robot_state_publisher`；启动 Web/MoveIt，或把 `start_moveit:=true` |
| `Robot tool TF unavailable` | 驱动、`robot_state_publisher` 和 MoveIt/URDF 是否已启动 |
| `Camera link/optical TF unavailable` | RealSense 是否发布对应 optical frame |
| 手眼 RMS 很大 | 先逐样本查角点间距和重投影；旧批次可能已损坏，应重采。再查姿态跨度、板尺寸、TCP/URDF |
| 头部相机外参漂移 | 标定板是否在夹爪中滑动、夹持是否刚性、两批会话是否一致；看 `TOOL_BOARD_*` 和残差表 |
| MoveIt 报 `complete state ... not yet known` | `/joint_states` 缺少 OP3 关节；重启 MoveIt 后补发完整 OP3 关节状态，或重启整套栈 |
| MoveIt 一直 `START_STATE_IN_COLLISION` | 检查 world/attached 是否残留 `calibration_board` 碰撞体；脚本在正常退出时会同时清理两者 |
| 三路相机缺少一路 | 先执行 `rs-enumerate-devices -s`，确认序列号和 USB 3.x 连接 |
| 夹爪 `/position` 无数据 | 先查 CAN、串口、供电和 `feedback_fresh`，不要继续标定 |
| 开度拟合 RMS 大 | 指爪松动、测量点太少或机械非线性，改用更多点/分段 |

相机或夹爪拆装、碰撞、线缆拉扯或安装位置变化后，必须重新标定；旧外参不能
继续用于抓取或 VLA 数据采集。
