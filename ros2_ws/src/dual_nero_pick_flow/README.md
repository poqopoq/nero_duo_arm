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
  "grasp_ready": true,
  "shape": {
    "short_side_px": 62.4,
    "long_side_px": 108.1,
    "aspect_ratio": 1.73,
    "fill_ratio": 0.78
  },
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

The flow only grasps when `grasp_ready=true`. This requires the object to be in the
2D grasp zone and within `target_depth_m ± depth_tolerance_m` in the right-wrist
camera optical frame.

The detector also captures a no-load mask baseline and reports relative
short-side/aspect-ratio deformation. The flow uses that signal as a safety
supervisor: a hard deformation limit stops immediately, while a warning only
triggers when the normal-force plateau and gripper closure indicate that the
tube is still being compressed. Unloaded tangential sensor bias is handled by
the adaptive grasp tare plus `tangent_noise_floor_n` and is not used here.

A standalone SAM2.1 tiny HTTP service generates the mask from a depth-valid
point inside the fixed grasp zone. The ROS node remains on system Python 3.10;
SAM2 runs in a torch/transformers environment and is normally accessed through
the SSH tunnel started by `deployment/scripts/remote_sam.sh`. The service also
supports the original SAM image models through `--backend sam`.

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
