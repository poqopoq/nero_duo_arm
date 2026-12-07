# dual_nero_webapp

Browser dashboard for the table-mounted dual NERO workspace. It provides:

- a live 3D view of the same dual-arm xacro used by ROS;
- seven joint sliders per arm with feedback from the drivers;
- one-click **Both Send** and **Both Park** using a synchronized `both_arms`
  MoveIt trajectory;
- per-arm and combined **Park** targets loaded from the installed support-pose YAML;
- webapp-side gate, motor-enable, and emergency-stop controls;
- per-arm arm/motor health plus **Clear faults** and guarded **Recover arm**;
- per-gripper **Open**, **Close**, arbitrary-position **Apply grip**, speed,
  and one-button **Clear obstruction** controls;
- an **Inference** panel that launches the interactive joint16 rollout and
  exposes **Training Home**, **Run**, **Reset**, **Stop**, task editing, and
  bridge-fault clearing without a second terminal;
- scene, left-wrist, and right-wrist camera tiles with color/depth switching;
- a compact synchronized dual-arm toolbar, independently scrollable desktop
  controls, and a responsive camera gallery that preserves the complete image
  and lets the page scroll when the browser viewport is too small.

Every **Send** and **Park** request goes to MoveIt's `/move_action` action.
MoveIt plans for `left_arm`, `right_arm`, or `both_arms`, checks the full
dual-arm robot and table collision model, and executes through the single
`dual_arm_controller`. A both-arm request is one 14-joint goal, so both arms
follow one synchronized trajectory rather than racing two independent requests.
The app does not bypass MoveIt with direct joint targets.

The collision model is currently static: URDF links, table, and configured
planning-scene geometry. Camera point clouds and OctoMap dynamic obstacles are
not connected, so the workspace must still be kept clear.

The complete Chinese operating manual, button reference, and HTTP/ROS command
examples are in `deployment/docs/12_usage_and_commands.md`.

The joint16 hardware runbook is
`deployment/docs/20_robotwin_joint16_real.md`.

## Run

Start the existing driver and camera stacks separately:

```bash
cd /home/work/nero_duo_arm/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch dual_nero_webapp webapp.launch.py
```

Or start everything together with safe defaults:

```bash
ros2 launch dual_nero_webapp webapp.launch.py \
  start_drivers:=true start_cameras:=true start_moveit:=true
```

Open `http://<robot-host>:8080`. The default bind address is `0.0.0.0`; use
`http_host:=127.0.0.1` when only local access is wanted.

`start_moveit:=true` starts `move_group` and the trajectory bridge.
`moveit_dry_run` defaults to `true`, which simulates bridge execution without
commanding the drivers. Use the following only after the real-hardware checks
have passed:

```bash
ros2 launch dual_nero_webapp webapp.launch.py \
  start_drivers:=true start_cameras:=true \
  start_moveit:=true moveit_dry_run:=false
```

If MoveIt is not running, the dashboard reports `MoveIt: unavailable` and
rejects motion requests. It never falls back to unchecked direct commands.
The status badge distinguishes `MoveIt: ready (DRY-RUN)` from
`MoveIt: ready (LIVE)`, and every dry-run Send/Park result explicitly reports
that no driver command was sent.

When the joint16 tmux session already started drivers, cameras, grippers,
MoveIt, and the VLA bridge, launch only the webapp process. Do **not** add
`start_moveit:=true`, or MoveIt will be started twice:

```bash
ros2 launch dual_nero_webapp webapp.launch.py
```

## Inference panel

The panel owns one interactive checkpoint rollout process, started through a
PTY so the deployment wrapper sees a terminal. The state machine is
`stopped → loading → idle → starting → running`, with `resetting`, `stopping`,
and `fault` transitions.

1. **Launch** starts `joint16_run_nero_drag_rollout.sh`, connects the bridge and policy
   server, and stops at the interactive prompt. It never sends `/start`, so the
   robot does not move.
2. **Run** sends `/start` and requires browser confirmation.
3. **Reset** sends `/reset` and requires confirmation. For joint16 the rollout
   loads `deployment/config/joint16_home.yaml`, so reset returns both arms and
   grippers to the native 16-key training home rather than the pose captured at
   launch. It also pauses inference and restores the initial task.
4. **Training Home** is available only while inference is stopped. It uses
   MoveIt to send both arms to the joint positions in the same home YAML.
   In live mode it first runs the guarded per-arm joint-limit recovery, so a
   power-off sag outside the joint limits is pulled back inside the deployment
   envelope before MoveIt plans home. Dry-run never performs that real recovery
   motion.
5. **Stop** sends `/stop`, closes the bridge stream gate, and terminates the
   rollout process group after a grace period.
6. **Set** sends `/subtask <text>`; it applies from the next policy inference.
7. **Clear bridge fault** sends the bridge's `clear_fault` command. It is only
   accepted while no inference process is alive and the bridge has no active
   goal or pending stream target.

Before launching, the backend checks that the rollout script exists and is
executable, the bridge socket exists, `127.0.0.1:7447` is listening, the bridge
schema is `joint16`, and no motion fault is latched.

While the inference process is alive, the backend rejects manual `/api/move`,
`/api/park`, gate, motor, gripper, clear-fault, recover, and cancel-motion
requests so two controllers cannot write joint commands at the same time.
**E-stop** and **Stop both** remain available and request inference shutdown
first.

## Safety interlocks

Both the webapp and the driver enforce control state:

1. The driver starts with `control_enabled=false`.
2. The webapp starts with its own gate closed.
3. Open the webapp gate with **Open gate**. This calls
   `/<side>/control_enable` and opens the driver gate.
4. Send commands only after the intended arm is enabled and the workspace is
   clear.
5. **E-stop** dispatches `/<side>/emergency_stop` first, then closes that
   side's gate and cancels the active trajectory/MoveIt goal. **Stop both**
   sends both hardware stops in parallel.

**Park** uses the support pose installed at
`share/dual_nero_webapp/config/support_pose.yaml`. It is available per arm
only when that arm's webapp gate is open, its motors are marked enabled, its
feedback is fresh (less than 1.5 seconds old), and the configured pose passes
the same joint-limit validation as manual commands. The browser asks for
confirmation before sending it. **Both Park** requires both per-arm poses and
the same readiness checks for both arms. Both Park targets mirror the joint16
training home so either arm is ready for replay or policy startup.

Park sends the configured support pose through MoveIt. The app waits for the
MoveIt result, so a successful response means MoveIt reported successful
planning and execution. It is collision-checked against the static robot/table
model, not against live camera data.

Each arm shows a health pill derived from the driver's `arm_status` and
`motor_status` diagnostics. When motors are disabled, `arm_status=6`
(`brake not released`) is displayed as `brakes set`; it is not by itself a
left/right-specific fault. If it appears while motors are enabled, the UI
shows `brake stuck`.

**Clear faults** sends the NERO joint-driver fault-clear command. It does not
reset the motion controller, release brakes, enable motors, or move the arm.
**Recover arm** and **Enable motors** are intentionally guarded: the control
gate must be closed and feedback fresh, and the browser asks for confirmation
that the arm is physically supported. Both run
`deployment/scripts/recover_joint_limits.sh --side <side> --ensure-enabled`,
which enables the motors, clearing latched faults first when needed, and ramps
`joint4`/`joint7` back inside the deployment caps with small position steps
when needed. The control gate stays closed afterwards; this is not a Park
command.

Each gripper panel provides **Open**, **Close**, arbitrary-position
**Apply grip**, a speed percentage, and **Clear obstruction**. Open/Close/Apply
rely on the gripper driver's default `auto_enable_on_command=true`; no separate
enable step is required. **Clear obstruction** first stops the jaws, resets the
latched hardware alarm, then commands them to open. It asks for confirmation
because the open command produces motion. If a move is rejected because
`auto_enable_on_command=false`, enable the gripper at launch or through the
driver's enable service.

Joint positions are clamped server-side to the conservative intersection of
the NERO driver and URDF limits before the MoveIt goal is built. The webapp
gate state is local to this process; if another tool changes
`/<side>/control_enable`, restart the webapp or use the gate button to
synchronize it. After a non-dry-run trajectory, the bridge closes the driver
gate but the webapp may still display its local gate as open until it is
toggled or restarted.

For cancellation, the webapp calls
`/dual_nero_trajectory_bridge/cancel_motion`, then requests cancellation of the
MoveIt goal. This is required because a MoveGroup cancel request alone does not
reliably interrupt the controller trajectory that is already executing. The
bridge latches the cancellation state, and the webapp calls
`/dual_nero_trajectory_bridge/clear_cancel` before submitting every new motion.
The top-bar **Cancel motion** button uses the same path without closing the
control gate or disabling the motors.

## Camera topics

The app subscribes to ROS topics, so it does not open the RealSense devices a
second time. Defaults match `dual_nero_cameras`:

```text
/camera_scene/color/image_raw
/camera_scene/aligned_depth_to_color/image_raw
/camera_left_wrist/color/image_raw
/camera_left_wrist/aligned_depth_to_color/image_raw
/camera_right_wrist/color/image_raw
/camera_right_wrist/aligned_depth_to_color/image_raw
```

Override any topic with a ROS parameter (for example
`scene_color_topic:=/my_camera/color/image_raw`) or set
`enable_cameras:=false` for an arm-only dashboard.

## HTTP endpoints

| Endpoint | Purpose |
| --- | --- |
| `/` | Dashboard |
| `/ws` | Joint commands and feedback |
| `/api/config` | Joint names, limits, and camera metadata |
| `/api/state` | Current feedback and control state |
| `/api/motion` | MoveIt availability and busy/active side |
| `/api/control_gate` | Open or close one driver control gate |
| `/api/enable` | Enable or disable one arm's motors |
| `/api/gripper` | Gripper position, speed, enable, and obstruction recovery |
| `/api/clear_faults` | Send the NERO joint fault-clear command for one arm |
| `/api/recover` | Clear faults, enable, and recover one arm inside J4/J7 limits |
| `/api/move` | Plan and execute one arm or both arms through MoveIt |
| `/api/cancel_motion` | Request cancellation of the active MoveIt motion |
| `/api/cameras` | Per-stream frame statistics |
| `/api/park` | Plan and execute one or both configured support poses |
| `/api/inference` | Inference state, task, bridge status, and recent PTY log |
| `/api/inference/launch` | Launch the interactive rollout without sending `/start` |
| `/api/inference/start` | Send `/start` (requires `confirm=true`) |
| `/api/inference/stop` | Send `/stop` and shut down the rollout |
| `/api/inference/reset` | Send `/reset` (requires `confirm=true`) |
| `/api/inference/home` | Move both arms to the configured joint16 training home with MoveIt; rejected while inference is active (requires `confirm=true`) |
| `/api/inference/task` | Send `/subtask <text>` |
| `/api/inference/clear_fault` | Clear a latched bridge fault (requires `confirm=true`) |
| `/api/emergency_stop` | Stop one arm and close its gate |
| `/api/emergency_stop_all` | Stop both arms in parallel |
| `/stream/<camera>/<mode>` | MJPEG stream (`color` or `depth`) |
| `/robot_urdf` | Xacro-expanded URDF for the browser 3D view |

The viewer loads Three.js and `urdf-loader` from CDN URLs in `static/index.html`.
The model follows the 10 Hz joint and gripper feedback by default. Moving a
joint slider temporarily previews the commanded arm pose, then returns to live
feedback after about 1.2 seconds. Joint and safety controls still work if the
CDN is unavailable, but the 3D view will not load. The dashboard has no
authentication; keep it on a trusted LAN.

## Not implemented yet

- camera point-cloud/OctoMap dynamic collision objects and scene editing;
- camera TF integration into MoveIt's `world` planning frame;
- trajectory preview, collision pre-check UI, and browser trajectory display;
- Cartesian, IK, and named-pose targets;
- gripper closed-loop force control (open/close, speed, e-stop, and obstruction
  recovery are implemented);
- velocity/acceleration controls in the UI (currently fixed at `0.05`);
- full hardware diagnostics, execution progress, authentication, and TLS.
