# dual_nero_adaptive_grasp

ROS 2 module for adaptive two-finger grasping with the OmniPicker 3 fingertip
six-axis force sensors.

Implemented behaviours:

- conservative dual-fingertip contact detection;
- online local stiffness estimation from force/position pairs;
- adaptive discrete position steps instead of a high-frequency integral loop;
- per-fingertip `Ft/Fn` friction-ratio monitoring;
- high-frequency force-vibration scoring;
- normal-force drop detection;
- slip-triggered force-target increase;
- ratcheting force increase on confirmed slip (no automatic force reduction);
- over-force, sensor-timeout, contact-loss and motion-timeout protection.

The node does not alter the low-level gripper driver. It publishes the existing
`/<side>_gripper/position_cmd` contract.

## Build

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  dual_nero_gripper_ft_sensor_msgs dual_nero_adaptive_grasp
source install/setup.bash
```

## Safe startup

Start the normal OP3 driver with tactile output first:

```bash
ros2 launch dual_nero_control right_gripper.launch.py \
  allow_motion:=false publish_tactile:=true tactile_rate:=1000.0
```

Start the adaptive module in dry-run:

```bash
ros2 launch dual_nero_adaptive_grasp adaptive_grasp.launch.py \
  side:=right dry_run:=true enable_motion:=false target_force_n:=4.0
```

Inspect:

```bash
ros2 topic echo /right_adaptive_grasp/diagnostics
ros2 topic echo /right_adaptive_grasp/state
ros2 service call /right_adaptive_grasp/tare std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/start std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/stop std_srvs/srv/Trigger "{}"
ros2 service call /right_adaptive_grasp/open std_srvs/srv/Trigger "{}"
```

Before enabling motion, calibrate and verify:

1. sensor normal axis for both fingertips;
2. normal sign for both fingertips;
3. force unit and scale;
4. zero/no-load noise;
5. minimum effective gripper position step;
6. force target and maximum-force limits.

Then restart the low-level driver with `allow_motion:=true`, start the adaptive
node with `dry_run:=false enable_motion:=true`, and begin with a low target force
and a compliant test object.

## Control notes

The force loop uses filtered fingertip normal force for control. The raw force
stream feeds the slip detector. The conservative normal force is the minimum of
the two fingertip normal readings, so one face cannot hide loss of contact on
the other.

The local stiffness is estimated as `dFn/dx`. A soft contact yields a larger
step; a stiff contact yields a smaller step. The controller never integrates a
position command at the sensor rate. It commands one discrete step and waits for
position convergence plus a settling interval before estimating again.

Slip risk combines:

- maximum per-fingertip `Ft/Fn`;
- rising friction ratio;
- high-frequency tangential force vibration;
- a drop in normal force.

On confirmed two-sided slip the module raises the target force by at least
`slip_force_step_n` and to at least `slip_margin * measured_force`. The
default no-slip mode never reduces the target automatically. While the arm
moves, the effective target is multiplied by `motion_force_margin`.

All force thresholds are expressed in calibrated sensor units. The defaults are
placeholders until the axis/unit/zero calibration is complete.
