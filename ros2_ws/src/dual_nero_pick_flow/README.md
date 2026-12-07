# dual_nero_pick_flow

Six-step vision-triggered pick flow:

1. start the normal robot/camera/gripper stack;
2. move the configured arm to a pre-grasp joint pose;
3. wait for an OpenCV detection whose object center is inside the grasp zone;
4. call `dual_nero_adaptive_grasp` and wait until it reaches `HOLD`;
5. record the actual force used and release the gripper;
6. publish the result and return to `DONE`.

The package does not replace the low-level arm, camera or gripper drivers. It is
an orchestration layer on top of `dual_nero_control` and
`dual_nero_adaptive_grasp`.

## Detection contract

`sam_object_detector` publishes `std_msgs/String` JSON on
`/pick_flow/object_detection`:

```json
{
  "object_id": "sam_object",
  "segmentation_source": "sam",
  "detected": true,
  "in_grasp_zone": true,
  "confidence": 0.8,
  "area_ratio": 0.04,
  "bbox": [250, 180, 120, 100],
  "center_px": [310, 230],
  "depth_m": 0.121,
  "target_depth_m": 0.12,
  "depth_tolerance_m": 0.015,
  "depth_error_m": 0.001,
  "depth_valid": true,
  "depth_in_range": true,
  "depth_valid_ratio": 0.96,
  "grasp_ready": true
}
```

The flow only grasps when `grasp_ready=true`. This requires the object to be in the
2D grasp zone and within `target_depth_m ± depth_tolerance_m` in the right-wrist
camera optical frame.

A standalone SAM HTTP service generates the mask from a depth-valid point inside
the fixed grasp zone. The ROS node remains on system Python 3.10; SAM runs in the
`lerobot` environment with torch/transformers.

## Build

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs dual_nero_adaptive_grasp dual_nero_pick_flow
source install/setup.bash
```

## Run

```bash
ros2 launch dual_nero_pick_flow pick_flow.launch.py \
  side:=right dry_run:=true enable_motion:=false target_force_n:=4.0
```

Then call:

```bash
ros2 service call /dual_nero_pick_flow/run std_srvs/srv/Trigger "{}"
# Wait for CALIBRATED
ros2 service call /dual_nero_pick_flow/continue std_srvs/srv/Trigger "{}"
```

The default configuration moves to the configured pre-grasp pose, holds the arm
stationary, tares the fingertip sensors, then waits for a depth-valid object in the
grasp zone. It closes the gripper in place without a second arm motion and holds
the grasp until `~/release` is called.

The flow publishes status on `/dual_nero_pick_flow/status` and the final result,
including `force_used_mean/min/max` and the CSV path, on
`/dual_nero_pick_flow/result`.
