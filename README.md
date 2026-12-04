# Collaborative Cartridge Replacement

A mobile carrier shuttles battery cartridges continuously between a **machine**
and a **charging station**, collaborating with two fixed **KUKA iiwa** robotic arms:

1. **Machine station (`kuka_1`):** The carrier brings a charged cartridge (cyan)
   on its flat deck. `kuka_1` moves it onto an open staging buffer beside the
   machine, loads the spent cartridge (orange) from the machine onto the carrier,
   and installs the fresh cartridge from the buffer into the machine.
2. **Charging station (`kuka_2`):** The carrier delivers the spent cartridge.
   `kuka_2` places it into the empty charging slot and loads a charged cartridge
   from the other slot back onto the carrier.
3. **Continuous loop:** The carrier returns to the machine and the cycle repeats.
   Overhead RGB cameras at each station check cartridge charge colors (cyan vs
   orange) without markers.

The project runs on **ROS 2 Humble** and **Gazebo Fortress** inside Docker.
Nav2 handles autonomous navigation around the central island, and the main launch
file lets you choose between two operating modes: **visual docking** (`docking`)
or **on-the-fly curved handover** (`flyby`).

## Setup

On an Ubuntu 22.04 host, install Git, Docker and X11 support (`xhost`).
Check Docker with `docker run --rm hello-world`. Then, on the host:

```bash
mkdir -p ~/Desktop
cd ~/Desktop
git clone https://github.com/ciromarigliano28-cmyk/FINAL_PROJECT_RL26_CIRO_MARIGLIANO.git collaborative_cartridge_replacement
cd collaborative_cartridge_replacement/ros2_docker
./docker_build_image.sh collaborative_cartridge_replacement
./docker_run_container.sh collaborative_cartridge_replacement collaborative_cartridge_replacement_sim Desktop/collaborative_cartridge_replacement/src
```

The last argument is relative to the host home directory and mounts `src` at
`/home/user/ros2_ws/src` (containing `cartridge_sim` and `ros2_iiwa_description`).
Append `--headless` if you want to start the container without X11 display forwarding.

Inside the container, build and source the workspace once:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
colcon build --symlink-install --packages-up-to cartridge_sim --cmake-args -DCMAKE_BUILD_TYPE=Release &&
source install/setup.bash
```

To open another shell inside the running container, run this **on the host**:

```bash
cd ~/Desktop/collaborative_cartridge_replacement/ros2_docker
./docker_connect.sh collaborative_cartridge_replacement_sim
```

In **every new container shell**, run:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
```

The run script removes the container when its main shell exits. Source edits
persist on the host; build files and `/tmp` logs stay inside the container, so
keep the main shell open between runs.

## Run the two-station cycle

Inside the container, after building and sourcing the workspace, choose one of
the two modes via `exchange_mode`:

### Mode 1 — Visual docking (`exchange_mode:=docking`, default)

The carrier navigates to each station with Nav2, aligns to the pedestal using
its front RGB camera (markerless visual docking), and holds still during the
exchange. While the carrier is docking, the KUKA arm tracks the approaching
cartridge in real time so it is already positioned above the handle as soon as
the carrier stops.

```bash
set -o pipefail
ros2 launch cartridge_sim industrial_cycle.launch.py \
  exchange_mode:=docking max_cycles:=0 rviz:=true \
  2>&1 | tee /tmp/cartridge_industrial.log
```

### Mode 2 — Collaborative fly-by (`exchange_mode:=flyby`)

Visual docking is skipped. Nav2 drives the carrier to the entry of a curved
corridor near the station; from there, the carrier follows a smooth curve while
exchanging live state and speed commands with the KUKA arm. The arm picks up the
cartridge **on the fly** as the carrier curves into reach, performs the station
swap, deposits the replacement cartridge **on the fly** onto the moving flat deck,
and immediately clears the carrier to curve away in parallel while the arm
finishes its last transfer.

```bash
set -o pipefail
ros2 launch cartridge_sim industrial_cycle.launch.py \
  exchange_mode:=flyby max_cycles:=0 rviz:=true \
  2>&1 | tee /tmp/cartridge_flyby.log
```

### What you see in Gazebo and RViz

- **Gazebo** shows the workshop with the central island, the machine with its
  open staging buffer, the two-slot charging station, the flat-deck mobile
  carrier, and both KUKA iiwa arms. Cartridge front panels glow **cyan** when
  charged and **orange** when spent.
- **RViz** shows the saved SLAM map (`maps/industrial_slam.yaml`), the Nav2
  planned path, the overhead camera detections at both stations, and (in
  `docking` mode) the front docking camera overlay. Each overlay displays
  `VISION ON` during detection and keeps the last frame marked `VISION OFF`
  afterwards.

Continuous operation (`max_cycles:=0`) is the default. Press `Ctrl+C` to stop
the simulation. Add `rviz:=false` to run without RViz, or `rviz:=false gz_args:="-r -s"`
for a headless run.

### Run a bounded test (1 or 2 cycles)

To run a fixed number of full cycles instead of looping continuously, pass
`max_cycles:=1` (or `max_cycles:=2`) with either `docking` or `flyby`:

```bash
set -o pipefail
ros2 launch cartridge_sim industrial_cycle.launch.py \
  exchange_mode:=flyby max_cycles:=1 rviz:=true \
  2>&1 | tee /tmp/cartridge_industrial_trial.log
```

Expected sequence in the terminal:

1. At the machine: `READY_FOR_SWAP` → `SWAP_COMPLETED` (spent cartridge loaded
   onto the carrier, fresh cartridge installed in the machine).
2. At the charger: `READY_FOR_RECHARGE` → `RECHARGE_COMPLETED` (spent cartridge
   placed in the free slot, charged cartridge loaded onto the carrier).
3. `CYCLE_COMPLETED cycle=1` and `TRIAL_COMPLETED cycle=1` confirm the run
   finished cleanly. Press `Ctrl+C` to close the launch.

To monitor the mission state or live robot-to-robot collaboration from a second
prepared container shell:

```bash
# High-level mission state
ros2 topic echo /cycle/state --qos-durability transient_local

# Real-time collaboration status from KUKA 1 and from the carrier
ros2 topic echo /kuka_1/collab/status
ros2 topic echo /carrier/collab/state
```

If something stops unexpectedly, a `FAULT` message prints the stage that halted
the sequence; inspect the saved log in `/tmp/` for details.

## Update the industrial SLAM map

Start the final scene in mapping mode:

```bash
ros2 launch cartridge_sim industrial_cycle.launch.py mapping:=true rviz:=true
```

In another prepared container shell, drive slowly around the workshop:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  --remap cmd_vel:=/carrier/cmd_vel -p speed:=0.15 -p turn:=0.4
```

Press `k` to stop, then save while SLAM is still running:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/cartridge_sim/maps/industrial_slam \
  --ros-args -p save_map_timeout:=30.0 -p map_subscribe_transient_local:=true
```

Saving replaces the YAML metadata. Check and restore the acquisition-specific
`world_from_map` calibration (`world_from_map: [-3.0, 0.15, 0.0]` in
`maps/industrial_slam.yaml`) before running the cycle.
Stop the mapping launch before starting the automatic mission. Rebuild and
source the workspace to install the saved map. The normal industrial launch
loads it automatically; `map:=/absolute/path/map.yaml` selects another map.

## Run the single-station trial

Inside the container:

```bash
set -o pipefail
ros2 launch cartridge_sim cooperative_pickup_trial.launch.py \
  rviz:=false continuous_descent:=false payload_compensation:=false \
  docking_speed_scale:=1.75 arm_speed_scale:=3.0 \
  2>&1 | tee /tmp/cartridge_deposit_trial.log
```

The launch starts one world, Nav2, perception and the arm. It initializes AMCL,
navigates to the approach point, visually docks and advances the carrier to the
exchange position. The arm waits for a fresh bay pose before gripping.

Look for these messages in order:

```text
Dock trial PASS
Carrier final approach complete
Carrier ready
Pickup lift PASS
Measured bay
Descent feedback
Fingers open under effort
Handle-to-hook clearance PASS
Measured vertical withdrawal
Placement PASS: gripper open, arm withdrawn, cartridge stable on the bay floor
```

If a hook is still near the handle, `Handle disengagement` messages appear
before withdrawal. Gazebo stays open after the monitor finishes. Check that
the cartridge is on the floor of the yellow bay and the gripper is above it.

The passing run on 18 November 2026 measured **3.14 mm hook clearance**,
**80.7–80.9 mm withdrawal**, and approximately **0 mm base height above the
floor** after withdrawal. Grasp-to-deposit took **76.7 simulated seconds**,
including two disengagement corrections. Navigation and docking precede that
timer. This records one passing full cycle; repeatability over different docking
outcomes is still to be measured.

The current configuration was also completed successfully on 22 November 2026
with **carrier speed 1.75× and arm speed 3×**. These are motion multipliers,
not simulation-clock acceleration. The full cycle at carrier speed 2× lost
the visual docking target near the pedestal; 1.75× is retained for the carrier.
The arm reached 3× successfully with stepped descent and payload compensation
disabled. These results record passing trials, not a repeatability study.

### Configure the motion speeds

| Argument | Default | Use |
| --- | --- | --- |
| `docking_speed_scale` | `motion_speed_scale` | Carrier navigation, visual docking and final approach; use `1.75`. |
| `arm_speed_scale` | `motion_speed_scale` | Arm approach, pickup, transfer, centering, stepped descent and withdrawal; use `3.0`. |
| `motion_speed_scale` | `1.0` | Common fallback when the two separate multipliers are omitted. |
| `placement_speed_scale` | `1.2` | Additional transfer, centering and stepped-descent scaling, within `0.5–1.25`. |
| `continuous_descent` | `true` | Use `false` for the validated descent in steps of at most 5 mm. |
| `payload_compensation` | `false` | Optional gravity-only payload trial; keep disabled for this configuration. |
| `rviz` | `true` | Use `false` to reduce display load. |

The separate carrier multiplier accepts `1.0`, `1.25`, `1.5`, `1.75`, `2.0`;
the arm also accepts `2.25`, `2.5`, `2.75`, `3.0`. To reproduce the earlier
motion timings, set both multipliers to `1.0`, keeping `placement_speed_scale`
at `1.2`. Joint velocity limits can lengthen placement references. Stability,
gripper and support checks are not shortened by the speed multiplier.

At the intermediate common multiplier of 1.25×, grasp-to-deposit took
**69.1 simulated seconds**, with a **17.60 s stepped descent**, **3.15 mm
hook clearance** and **80.7 mm withdrawal**. No exact duration is recorded
here for the successful 3× arm trial.

Dock perception runs after the Nav2 approach. Once the visual reference for
the straight final approach is captured, image processing is switched off and
odometry tracks the remaining motion. Navigation timeouts distinguish simulated
time from wall time, so a slow simulation does not exhaust a 120-second
navigation allowance after only 35 simulated seconds.

Keep the log before exiting the container. From a host terminal:

```bash
docker cp collaborative_cartridge_replacement_sim:/tmp/cartridge_deposit_trial.log \
  /tmp/cartridge_deposit_trial.log
```

## Check each subsystem

Stop the previous launch with Ctrl+C and close Gazebo before each standalone
test below. Use a second prepared container shell for observations and commands.

### Simulation, mobile base and sensors

```bash
ros2 launch cartridge_sim workshop.launch.py
```

In the second shell:

```bash
ros2 topic echo /clock --once
ros2 topic echo /carrier/odom --once --field pose.pose.position
timeout 2s ros2 topic pub -r 10 /carrier/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.15}}'
ros2 topic pub --once /carrier/cmd_vel geometry_msgs/msg/Twist '{}'
ros2 topic echo /carrier/odom --once --field pose.pose.position
ros2 topic echo /carrier/scan --once --qos-reliability best_effort
ros2 topic echo /carrier/dock_camera/camera_info --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo odom carrier/base_link/lidar --ros-args -p use_sim_time:=true
```

Simulation time should advance, odometry X should increase during the straight
motion, and the zero Twist should stop the carrier. Check that the scan has
returns and camera intrinsics are published. Stop `tf2_echo` with Ctrl+C.

Open `rviz2 --ros-args -p use_sim_time:=true`. Set Fixed Frame to `odom`, add
LaserScan on `/carrier/scan` with Best Effort reliability, and Image on
`/carrier/dock_camera/image_raw`. Confirm that the scene and scan change as
the carrier moves.

### Mapping

Start a fresh world with SLAM:

```bash
ros2 launch cartridge_sim workshop.launch.py slam:=true
```

In the second shell:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/carrier/cmd_vel -p speed:=0.15 -p turn:=0.4
```

Drive around the island with `i`, turn with `j`/`l`, and stop with `k`.
In RViz, set Fixed Frame to `map` and add Map on `/map`. The wall and island
contours should build up without large duplicate outlines.

With the carrier stopped and SLAM still running, save a separate test map
from another shell:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/cartridge_sim/maps/workshop_remap
```

Expect YAML and PGM files. The launches use the included `workshop_slam.yaml`
by default.

### Localization and navigation

Start a fresh trial:

```bash
ros2 launch cartridge_sim navigation.launch.py
```

Open RViz, set Fixed Frame to `map`, add Map `/map`, LaserScan `/carrier/scan`
and Path `/plan`. Use **2D Pose Estimate** near `(0, 0)`, facing positive map X.
Check that the live scan lines up with the map. In the second shell:

```bash
ros2 lifecycle get /bt_navigator
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 4.6, y: 0.0}, orientation: {w: 1.0}}}}' \
  --feedback
```

Wait for lifecycle state `active [3]` before sending the goal. The carrier
should pass around the island, the remaining distance should decrease, and
the action should finish with `SUCCEEDED`. A previous navigation test took
37.5 simulated seconds. For localization alone, use `localization.launch.py`.

### Visual docking and recovery

For the automatic mobile-only test:

```bash
ros2 launch cartridge_sim dock_trial.launch.py rviz:=false
```

Expect `Dock trial PASS`. In a separate run, test a brief interruption of vision:

```bash
ros2 launch cartridge_sim dock_trial.launch.py rviz:=false inject_loss:=true
```

Expect `Visual target stale`, `Visual target recovered`, then `Dock trial PASS`.
The controller stops forward motion and can make a bounded yaw search toward
the last reference. Docking confirms fresh estimates within 7 cm and 4 degrees.

To run docking manually, start a fresh trial:

```bash
ros2 launch cartridge_sim dock_perception.launch.py validate_pose:=true rviz_profile:=minimal
```

Initialize AMCL in RViz and send the same Nav2 goal from the navigation test.
After `SUCCEEDED`, check the visual target and start the local controller:

```bash
ros2 topic echo /carrier/dock/pedestal_pose --once --qos-reliability best_effort
ros2 topic echo /carrier/dock/exchange_goal --once --qos-reliability best_effort
ros2 run cartridge_sim visual_dock.py --ros-args -p use_sim_time:=true
```

Expect `Docking reached visual tolerances`. Enable Image
`/carrier/dock/overlay` in RViz to inspect the detected ribs. The pose-check
node compares the estimate against Gazebo and prints the error. Keep teleop
idle while the docking controller is running.

### Arm interfaces and effort control

Start the arm in position mode:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py
```

In the second shell:

```bash
ros2 control list_controllers -c /iiwa/controller_manager
ros2 control list_hardware_interfaces -c /iiwa/controller_manager
ros2 action send_goal /iiwa/arm_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [iiwa_joint_a1, iiwa_joint_a2, iiwa_joint_a3, iiwa_joint_a4, iiwa_joint_a5, iiwa_joint_a6, iiwa_joint_a7], points: [{positions: [0.35, 0, 0, 0, 0, 0, 0], time_from_start: {sec: 3}}]}}'
ros2 topic echo /iiwa/joint_state_broadcaster/joint_states --once
```

Expect active `joint_state_broadcaster` and `arm_trajectory_controller`, action
success, and A1 near 0.35 rad. Match measurements by joint name.

For effort hold, restart with:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort
```

A2 bends by 0.15 rad and holds. For the 30 mm Cartesian test, use a separate run:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort cartesian_demo:=true
```

Check `Cartesian result` and `Cartesian tracking` in the log. A previous test
measured 29.38 mm motion with 0.70 mm final error. The active arm controller
should now be `effort_controller`. Inspect its output with:

```bash
ros2 topic echo /iiwa/effort_controller/commands --once
```

KDL computes the path, gravity and inertia. Joint PD feedback generates torque
commands, limited before publication. The control law is
`tau = saturate(g(q) + M(q) [Kp (qd-q) + Kd (dqd-dq)])`.

### Pregrasp, gripper and vertical pickup

Start a fresh manual approach:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort \
  machine_approach_demo:=true open_gripper:=true extraction_distance_mm:=80.0
```

The arm moves above the handle and descends 80 mm. In the second shell:

```bash
ros2 service call /iiwa/machine_approach_status std_srvs/srv/Trigger '{}'
ros2 run tf2_ros tf2_echo iiwa_link_0 gripper_tcp --ros-args -p use_sim_time:=true
```

Wait for `success: true` before closing the gripper. Stop `tf2_echo` with Ctrl+C.
The nominal handle is `[0, 0.730, 0.340]` m in `iiwa_link_0`; pregrasp is
80 mm above it. The TCP is 80 mm along the flange +Z axis.

```bash
ros2 action send_goal /iiwa/gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [iiwa_upper_finger_joint, iiwa_lower_finger_joint], points: [{positions: [0.010, 0.006], time_from_start: {sec: 2}}]}}'
ros2 topic echo /iiwa/gripper_controller/controller_state --once
ros2 control load_controller -c /iiwa/controller_manager \
  --set-state inactive gripper_force_controller &&
ros2 control switch_controllers -c /iiwa/controller_manager --strict \
  --deactivate gripper_controller --activate gripper_force_controller
ros2 topic pub --once /iiwa/gripper_force_controller/commands \
  std_msgs/msg/Float64MultiArray '{data: [0.40, 0.60]}'
```

After two simulated seconds, apply the final grasp force:

```bash
ros2 topic pub --once /iiwa/gripper_force_controller/commands \
  std_msgs/msg/Float64MultiArray '{data: [0.90, 1.10]}'
```

After another two simulated seconds, start passive measurements in a third shell:

```bash
ros2 run cartridge_sim measure_extraction.py --ros-args \
  -p use_sim_time:=true -p pickup_lift:=true
```

Wait for `Baseline captured`, then request the lift from the second shell:

```bash
ros2 service call /iiwa/test_extraction std_srvs/srv/Trigger '{}'
```

The service name comes from an earlier extraction test. It now reverses the
vertical approach. Watch cartridge/TCP Z, tilt and drift. The original base is
at world Z = 0.860 m. The automatic lift check requires at least 3 mm clearance.
After `Extraction arm result`, an isolated 90-degree transfer can be tested with:

```bash
ros2 service call /iiwa/test_pickup_transfer std_srvs/srv/Trigger '{}'
```

This tests the grasp during the arc. Restart before another pickup or transfer;
these requests run once per trial. For automatic pickup only, use a fresh
`ros2 launch cartridge_sim machine_extraction_trial.launch.py` and expect
`Pickup lift PASS`.

For an offline reachability check:

```bash
xacro "$(ros2 pkg prefix --share cartridge_sim)/urdf/workshop_iiwa.urdf.xacro" \
  open_gripper:=true -o /tmp/workshop_iiwa.urdf
ros2 run cartridge_sim check_iiwa_pregrasp /tmp/workshop_iiwa.urdf --pickup-path
ros2 run cartridge_sim check_iiwa_pregrasp /tmp/workshop_iiwa.urdf \
  --nominal-transfer -0.716 0.248 -90.0
```

Expect valid samples and positive joint margins. These commands check kinematics;
physical grasp and contact behavior are checked in Gazebo.

## Observe the cooperative handoff manually

Run these three processes in the same container, each in its own prepared shell.
They reproduce the full launch while exposing the subsystems separately.

**Terminal A — carrier**

```bash
ros2 launch cartridge_sim dock_trial.launch.py hold_exchange:=true rviz:=false \
  motion_speed_scale:=1.75
```

**Terminal B — arm in the existing world**

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py start_workshop:=false \
  command_interface:=effort machine_approach_demo:=true open_gripper:=true \
  extraction_distance_mm:=80.0 placement_speed_scale:=1.2 motion_speed_scale:=3.0
```

Start B while the carrier navigates. Wait for `Carrier final approach complete`
and a successful arm approach. In Terminal C, inspect:

```bash
ros2 topic echo /carrier/exchange/ready_pose --once
ros2 service call /iiwa/machine_approach_status std_srvs/srv/Trigger '{}'
ros2 control list_controllers -c /iiwa/controller_manager
```

The carrier should be stopped. `ready_pose` must be refreshed continuously in
`iiwa_link_0`. Keep Terminal A running to maintain readiness.

**Terminal C — start the guarded arm sequence**

```bash
ros2 run cartridge_sim measure_extraction.py --ros-args \
  -p use_sim_time:=true -p automatic:=true -p wait_for_dock:=true \
  -p pickup_lift:=true -p extraction_distance_mm:=80.0 -p continuous_descent:=false \
  -p payload_compensation:=false
```

Start from a fresh trial so pickup has not already been requested. The
coordinator performs the same guarded stages as the full launch. During motion,
use another shell to inspect:

```bash
ros2 service call /iiwa/placement_motion_status std_srvs/srv/Trigger '{}'
ros2 topic echo /iiwa/placement_correction --once
ros2 topic echo /iiwa/joint_state_broadcaster/joint_states --once
```

`success: false` is expected while a motion is still settling. The correction
topic publishes only when a new adjustment is needed.

## How the deposit is checked

The monitor measures the cartridge against the four bay edges. It centers the
load, descends in steps of at most 5 mm, then opens the fingers with measured
outward force. Each finger reaches −16 mm, giving 72 mm between the hook tips.
If the handle is still caught, small horizontal corrections create clearance.
The arm then withdraws 80 mm from its measured release pose.

The main checks are:

- Before descent, at least 14 mm front/rear margins, 2 mm lateral margins
  and 5 mm height above the lips.
- During descent, fresh poses and measured progress toward the floor.
- Before withdrawal, open fingers, supported cartridge and at least 2 mm
  handle-to-hook clearance. Disengagement uses up to three 8 mm corrections.
- During withdrawal, the cartridge must stay in the bay and on its support.
  Supported contact allows up to 0.1 mm simulated outline penetration.
- After withdrawal, all base corners must be within −3 to +5 mm of the floor
  and stable within 1 mm for one simulated second.

`Placement PASS` requires all these stages. Margin logs use millimetres; ROS
translations and finger positions use metres. The bay floor is at carrier
Z = 0.61 m and its lip top at 0.65 m. A negative `clearance above lip` is normal
once the cartridge enters the bay.

The arm may hold a static target error under load. Placement uses the measured
cartridge geometry to correct it. After release, `relative drift` increases
because the TCP moves away from the stationary handle.

The single-station trial uses ROS actions for navigation and gripper
trajectories, with topics and Trigger services for arm coordination. The
two-station cycle uses `ExchangeCartridges` actions and Cartesian motion
services. Manipulation feedback comes from synchronized Gazebo poses and TCP
transforms. Local docking uses the camera.

## Files to read

| File under `src/cartridge_sim` | Purpose |
| --- | --- |
| `launch/industrial_cycle.launch.py` | Two-station simulation (`docking` and `flyby` modes), navigation, perception and RViz. |
| `scripts/industrial_cycle.py` | Carrier routes, docking, curved fly-by pass and the continuous exchange sequence. |
| `scripts/station_exchange.py` | Pick, transfer, real-time tracking and on-the-fly deposit at either station. |
| `msg/`, `srv/`, `action/` | Custom ROS 2 interfaces for real-time collaboration, Cartesian servoing and station exchanges. |
| `cartridge_cycle/` | Workshop generation, cartridge timers, pose feedback and vision. |
| `config/industrial_cycle.rviz` | Live map and the three camera overlays. |
| `launch/cooperative_pickup_trial.launch.py` | Single-station trial. |
| `scripts/measure_extraction.py` | Stage sequence, geometry checks, release and disengagement. |
| `src/iiwa_effort_hold.cpp` | KDL paths, stage services and effort control. |
| `scripts/dock_trial.py`, `visual_dock.py` | Navigation, docking, recovery and carrier readiness. |
| `scripts/dock_perception.py`, `check_dock_pose.py` | Visual pose estimation and comparison with Gazebo. |
| `urdf/workshop_iiwa.urdf.xacro` | Arm mount and gripper geometry. |
| `scripts/navigation_wait.py`, `docking_timing.py` | Simulated-time deadlines and visual-target freshness. |
| `config/dock_camera_bridge.yaml` | Lazy carrier image delivery. |
| `config/iiwa_mount_controllers.yaml` | Controller interfaces and gains. |
| `worlds/workshop.sdf` | Workshop, machine, carrier and cartridges. |

If something stops, keep the log and check the last completed stage. A missing
`iiwa_description/package.sh` means the workspace dependency needs building.
Missing targets usually require checking TF, timestamps and camera visibility.
After changing Xacro or SDF, restart Gazebo; rebuild C++ and newly installed
files. Check `/clock` has one publisher if simulation time jumps backwards.

The integrated cycle was validated in the development container. A complete
fresh-host installation and image rebuild remain to be checked.
