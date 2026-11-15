# Collaborative Cartridge Replacement

A differential-drive robot delivers a spare cartridge to a machine. A fixed arm
moves the spent cartridge into an empty tray slot and installs the spare. The
mobile robot leaves only once the arm clears the transfer area. A successful
mission ends with the spare seated, the spent cartridge on the tray, and the
mobile robot back at its base.

## Current milestone

The carrier previously demonstrated mapping, AMCL, Nav2 and markerless
docking, including recovery from interrupted vision estimates. The fixed iiwa
now approaches the machine, grips the spent cartridge and pulls it
horizontally along the guides in Gazebo. The automated 160 mm trial moved the
cartridge 155.82 mm. Extraction beyond the guide support, transfer and
reinsertion are future milestones.

The machine and seated cartridge moved 250 mm in world +Y for arm reach.
The existing navigation map describes the earlier workshop geometry. The
mapping, navigation and docking procedures below are retained for the later
integration check. See [the milestone handoff](INTEGRATION_NOTES.md).

## Setup from a clean machine

The image build, source mount, container workspace build and Gazebo launch
were verified on the development PC. A run on a fresh host is pending.

### 1. Prepare the host

The reference environment is Ubuntu 22.04 on a Linux PC with internet access.
Install Docker Engine using the [Docker Ubuntu instructions](https://docs.docker.com/engine/install/ubuntu/).
ROS 2, Gazebo and colcon are provided by the image.

Verify Docker before building anything:

```bash
docker run --rm hello-world
```

If the daemon is stopped, run `sudo systemctl start docker`. If the socket
reports permission denied, follow the [Docker Linux post-installation guide](https://docs.docker.com/engine/install/linux-postinstall/)
to configure access and then sign out and back in. The Docker group grants
root-level access to the host.

### 2. Obtain the source and build the image

Install Git with `sudo apt-get install git` if needed. While the repository is
private, clone with a GitHub account that has access.

```bash
mkdir -p ~/Desktop
cd ~/Desktop
git clone https://github.com/ciromarigliano28-cmyk/FINAL_PROJECT_RL26_CIRO_MARIGLIANO.git collaborative_cartridge_replacement
cd collaborative_cartridge_replacement/ros2_docker
./docker_build_image.sh collaborative_cartridge_replacement
```

The course script builds an image from the Dockerfile in that directory and
passes the host user and group IDs to the build. The image provides ROS 2
Humble, Gazebo Fortress and the ROS–Gazebo bridge.

### 3. Build and start the simulation

From `ros2_docker/` on the host, start the container using the course script.
This example assumes the project is in your Desktop directory and uses a local
X11 session with `xhost` available (`x11-xserver-utils` on Ubuntu).

```bash
./docker_run_container.sh collaborative_cartridge_replacement collaborative_cartridge_replacement_sim Desktop/collaborative_cartridge_replacement/src
```

The third argument is the path to the source directory relative to your home
directory. The script mounts it at `/home/user/ros2_ws/src`, so edits made
there inside the container persist on the host. The course script uses host
networking, X11 access and a privileged container.

Inside the container, run `ls /home/user/ros2_ws/src`. The workspace contains
`cartridge_sim` and the included `ros2_iiwa_description` directory. ROS 2
identifies the latter as package `iiwa_description`.

From the container shell, build the workspace and run the automated docking demo:

```bash
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
colcon build --symlink-install --packages-select cartridge_sim &&
  source install/setup.bash &&
  ros2 launch cartridge_sim dock_trial.launch.py
```

This starts Gazebo, AMCL, Nav2, markerless perception, pose validation and RViz.
The trial initializes AMCL at the default spawn and sends the Nav2 approach
goal at (4.6, 0.0) in the map frame. After Nav2 succeeds, the camera guides
the last stretch. The carrier stops and confirms five fresh estimates after
settling within 7 cm of the visual target and 4 degrees of its heading.
Look for `Dock trial PASS: Docking reached visual tolerances`. The simulator
stays open for inspection. Press Ctrl+C to stop it.

| Launch argument | Effect |
| --- | --- |
| `rviz_profile:=minimal` | Grid and map. Default for the automated trial. |
| `rviz_profile:=debug` | Adds LiDAR and the Nav2 path. Enable Docking overlay manually. |
| `rviz_profile:=full` | Opens the debug displays with the annotated camera enabled. Use minimal if rendering stalls. |
| `rviz:=false` | Runs without RViz. |
| `inject_loss:=true` | Withholds target estimates from the controller for 1.4 s during approach. Default is false. |

For the recovery test, stop the previous launch and run:

```bash
ros2 launch cartridge_sim dock_trial.launch.py inject_loss:=true
```

Expect `Visual target stale`, then `Visual target recovered`, then
`Dock trial PASS`. This validates stop and resume when estimates are
interrupted. Recovery of a rib that physically leaves the image remains
an open test. In the recorded recovery run, the final residual relative to
the Gazebo exchange bay was about 4.8 cm forward, 0.5 cm left and +2.5 degrees
in yaw. Compute the residual by subtracting `Exchange error` from
`Exchange goal` after converting meters and centimeters consistently.

If RViz resets repeatedly with `Detected jump back in time`, use
`ros2 topic info /clock` to check that there is one publisher. Run only one
simulation launch in this ROS domain and Gazebo partition. Apply both
environment variables in every container shell used for the demo.

## Workshop and sensor checks

Stop the docking trial before starting the workshop alone:

```bash
ros2 launch cartridge_sim workshop.launch.py
```

### 4. Check the result

With the launch still running, open a second host terminal:

```bash
cd ~/Desktop/collaborative_cartridge_replacement/ros2_docker
./docker_connect.sh collaborative_cartridge_replacement_sim
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
ros2 topic echo /clock --once
```

The expected output is a `clock` message with `sec` and `nanosec` fields.
Run the last command again to confirm that simulation time is advancing. If
the launch reports that `ros_gz_sim` is missing, check that you are inside the
project container and that the image build completed. If the topic exists
but no message arrives, check the Gazebo and bridge logs in the first terminal.

### 5. Drive the carrier and inspect the scan

With Gazebo running, use the second container shell to read odometry before
and after a short forward command:

```bash
ros2 topic echo /carrier/odom --once --field pose.pose.position
timeout 2s ros2 topic pub -r 10 /carrier/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.15}}'
ros2 topic pub --once /carrier/cmd_vel geometry_msgs/msg/Twist '{}'
ros2 topic echo /carrier/odom --once --field pose.pose.position
```

The timeout stops the publisher. The zero Twist stops the carrier.
A straight run should increase odometry `x` while leaving `y` nearly constant.

```bash
ros2 topic echo /carrier/scan --once --qos-reliability best_effort
ros2 run tf2_ros tf2_echo odom carrier/base_link/lidar \
  --ros-args -p use_sim_time:=true
```

Stop `tf2_echo` with Ctrl+C. Open RViz with
`rviz2 --ros-args -p use_sim_time:=true`. Set **Fixed Frame** to `odom`,
add **LaserScan** on `/carrier/scan`, and select **Best Effort** reliability.
From the initial pose, the visible returns trace the walls and the near edge
of the storage island.

Stop the launch with Ctrl+C and exit the first shell to remove the container.
After editing an existing symlink-installed SDF or launch file, restart the
launch to load the changes. Rebuild the workspace for compiled changes or new
installed files. Rebuild the image after Dockerfile changes.

## Mapping with SLAM Toolbox

Stop the previous launch before starting another simulation mode.

```bash
ros2 launch cartridge_sim workshop.launch.py slam:=true
```

In RViz, switch **Fixed Frame** to `map` and add **Map** on `/map`. Use
**Transient Local** durability if opening RViz after the map was published.
Keep the LaserScan display to compare the live returns with the map.

In a second shell in the same container, run:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/carrier/cmd_vel -p speed:=0.15 -p turn:=0.4
```

Use `i` to move forward, `j` or `l` to turn, and `k` to stop. Drive around
the island with clearance and stop before switching focus. Wheel spin against
an obstacle can introduce odometry drift and duplicate wall contours. The
DiffDrive plugin uses an empirically calibrated wheel separation of 0.65 m
against the 0.72 m geometric wheel spacing. The side guard makes the station
visible at the LiDAR's scan height of 0.82 m.

Once the map covers the workshop and the carrier is stopped, save it while
SLAM is still running. Use a separate name to preserve the reference map:

```bash
mkdir -p ~/ros2_ws/src/cartridge_sim/maps
ros2 run nav2_map_server map_saver_cli \
  -f ~/ros2_ws/src/cartridge_sim/maps/workshop_remap
```

The saver writes a YAML file and PGM image. The included `workshop_slam` map is
used by default. `workshop_baseline` predates the side guard, and
`workshop_guard_odom` is the diagnostic map generated with scan matching off.

## Localization and autonomous navigation

Stop SLAM and the keyboard node. Start the launch that loads the reference map,
runs AMCL and starts the Nav2 planner and controller:

```bash
ros2 launch cartridge_sim navigation.launch.py
```

For AMCL alone, use `ros2 launch cartridge_sim localization.launch.py`.
That launch also accepts `map:=/absolute/path/to/map.yaml`.

1. Open RViz with `rviz2 --ros-args -p use_sim_time:=true`. Set **Fixed Frame**
   to `map` and add **Map** on `/map` and **Path** on `/plan`.
2. After each fresh launch, use **2D Pose Estimate** near `(0, 0)`, pointing
   along positive map X toward the island. AMCL uses this initial estimate
   to publish `map → odom`. The map can already be visible before that
   transform is available.
3. Wait for `ros2 lifecycle get /bt_navigator` to report `active [3]`.
   Check that the LiDAR returns align with the map before sending a goal.

From a second container shell, send the verified goal beyond the island:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 4.6, y: 0.0}, orientation: {w: 1.0}}}}' \
  --feedback
```

The carrier should follow the planned detour around the island. In the
verified run, it reported `SUCCEEDED` after 37.5 s of simulation time with
zero recoveries. The last reported position was `(4.526, 0.128) m`, about
0.15 m from the requested goal and within the 0.20 m position tolerance.
Verify physical motion in Gazebo and decreasing distance in the action
feedback as well as the final status.

AMCL, the map server and Nav2 use simulation time. The tested configuration
uses `map` for both costmaps and for recovery behavior. If the path appears
but the carrier stays still, check the controller log for TF errors and check
`map → base_link` with
`ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true`.

## Run visual docking manually

Stop any running simulation launch, then start navigation, perception and
pose validation from the container:

```bash
cd ~/ros2_ws
source install/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
ros2 launch cartridge_sim dock_perception.launch.py validate_pose:=true rviz_profile:=minimal
```

In RViz, use **2D Pose Estimate** near (0, 0), facing positive map X.
In a second shell in the same container, source the workspace and set
`ROS_DOMAIN_ID=42` and `IGN_PARTITION=cartridge_docking_ciro` as above.
Wait for `ros2 lifecycle get /bt_navigator` to report `active [3]`, then
send the approach goal:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 4.6, y: 0.0}, orientation: {w: 1.0}}}}' \
  --feedback
```

After Nav2 reports `SUCCEEDED` and the carrier has stopped, check that the
perception node publishes a target, then start the visual controller:

```bash
ros2 topic echo /carrier/dock/exchange_goal --once
ros2 run cartridge_sim visual_dock.py --ros-args -p use_sim_time:=true
```

Keep teleop and further Nav2 goals idle while the controller commands
`/cmd_vel`. The controller reports `Docking reached visual tolerances`
after confirming the final pose. With the carrier stopped, inspect
`Exchange goal` and `Exchange error` in the launch terminal to check the
residual against Gazebo. To inspect the detected ribs in RViz, add an Image
display on `/carrier/dock/overlay` with Best Effort reliability.

## Fixed iiwa and horizontal cartridge extraction

### Run the automated trial

Use the Docker setup above. Build the image from the updated Dockerfile on a
clean machine. The iiwa description, meshes and upstream revision are included
under [src/ros2_iiwa_description](src/ros2_iiwa_description/UPSTREAM.md).
Inside the running container:

```bash
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export IGN_PARTITION=cartridge_docking_ciro
colcon build --symlink-install --packages-select iiwa_description cartridge_sim
source install/setup.bash
ros2 launch cartridge_sim machine_extraction_trial.launch.py \
  extraction_distance_mm:=160.0 extraction_kp:=18.0
```

The launch starts the workshop and mounts the iiwa, activates the effort
controller and gripper, moves to pregrasp, and advances 80 mm to the handle.
It closes the fingers to 10 mm and 6 mm, switches to direct force commands,
and applies `[0.40, 0.60]` N followed by `[0.90, 1.10]` N. Once the
measurement node has paired a cartridge pose and TCP transform, it requests
the horizontal pull. Look for `Extraction extension IK validated: 30
waypoints`, `Extraction arm result`, and the final `dY cartridge`,
`dY TCP` and `relative drift` readings. Gazebo stays open for inspection.
Stop the launch before repeating a trial.

The extraction distance defaults to 32 mm and accepts values up to 160 mm.
The extraction gain defaults to 18. Use 9 to reproduce the initial 32 mm
comparison. Trial durations use simulated time. Gazebo model pose is used
for evaluation. TCP motion is reconstructed from measured joint states via
TF, and relative drift is computed in the cartridge frame from synchronized
samples. A completed launch sequence reports data for inspection.

| Requested pull | Extraction gain | Cartridge travel | TCP travel | Final arm Y error | Peak 3D relative drift |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 32 mm | 9 | 24.72 mm | 24.75 mm | 7.24 mm | 0.53 mm |
| 32 mm | 18 | 28.39 mm | 28.40 mm | 3.58 mm | 0.80 mm |
| 80 mm | 18 | 76.78 mm | 76.80 mm | 3.18 mm | 0.80 mm |
| 120 mm | 18 | 116.34 mm | 116.36 mm | 3.62 mm | 0.91 mm |
| 160 mm | 18 | 155.82 mm | 155.84 mm | 4.14 mm | 0.96 mm |

The 160 mm trial finished at cartridge XYZ `[3.5000, 1.0842, 0.8600]` m
with yaw about −0.06°. The nominal center of mass reaches the front of the
guides after 180 mm of horizontal travel. The cartridge base clears the
guides after approximately 410 mm in the ideal horizontal geometry.

### Check the arm and Cartesian control manually

Run each launch in a separate trial. In every shell, source the workspace and
export the same ROS domain and Ignition partition as above.

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py
```

From another container shell:

```bash
ros2 control list_controllers -c /iiwa/controller_manager
ros2 control list_hardware_interfaces -c /iiwa/controller_manager
ros2 action send_goal /iiwa/arm_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [iiwa_joint_a1, iiwa_joint_a2, iiwa_joint_a3, iiwa_joint_a4, iiwa_joint_a5, iiwa_joint_a6, iiwa_joint_a7], points: [{positions: [0.35, 0, 0, 0, 0, 0, 0], time_from_start: {sec: 3}}]}}'
ros2 topic echo /iiwa/joint_state_broadcaster/joint_states --once
ros2 run tf2_ros tf2_echo world iiwa_tool0 --ros-args -p use_sim_time:=true
```

Expect both controllers active, an A1 reading near 0.35 rad, and a tool yaw
near 0.35 rad. The fixed mount is at world XYZ `[3.50, 0.15, 0.70]` m.
Match joint measurements by name.

For the effort hold and free-space Cartesian checks, use these launches in
separate runs:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort cartesian_demo:=true
```

The hold bends A2 by 0.15 rad relative to the captured start. The Cartesian
demo prepares the elbow and moves the flange down 30 mm at fixed orientation.
The observed motion was 29.38 mm with 0.70 mm final position error and 0.60 mm
peak position tracking error. KDL supplies gravity and inertia for
`tau = sat(g(q) + M(q) [Kp (qd − q) + Kd (dqd − dq)])`. The base gains are
9 and 6. For extraction the damping gain is twice the square root of the
configured proportional gain.

### Check pregrasp, gripping and extraction manually

Use the following launch for the approach and manual extraction sequence:

```bash
ros2 launch cartridge_sim iiwa_mount.launch.py command_interface:=effort \
  machine_approach_demo:=true open_gripper:=true extraction_distance_mm:=160.0
```

For a pregrasp-only run, use `machine_pregrasp_demo:=true` in place of
`machine_approach_demo:=true`. Check the machine targets and current TCP with
`tf2_echo`. In `iiwa_link_0`, the nominal handle is
`[0, 0.795, 0.235]` m and the pregrasp is `[0, 0.715, 0.235]` m.
The TCP is 80 mm along the flange +Z axis. The observed pregrasp error was
1.05 mm, and the open-gripper approach stopped 2.14 mm from the handle center.

```bash
ros2 run tf2_ros tf2_echo iiwa_link_0 machine_pregrasp
ros2 run tf2_ros tf2_echo iiwa_link_0 machine_nominal_handle
ros2 run tf2_ros tf2_echo iiwa_link_0 gripper_tcp --ros-args -p use_sim_time:=true
```

Run the TF checks separately and stop each with Ctrl+C. To reproduce the
nominal pregrasp IK check without moving the arm, generate the URDF and run
the checker. Its last argument is the Y offset from the original pregrasp.

```bash
xacro "$(ros2 pkg prefix --share cartridge_sim)/urdf/workshop_iiwa.urdf.xacro" \
  -o /tmp/workshop_iiwa.urdf
ros2 run cartridge_sim check_iiwa_pregrasp /tmp/workshop_iiwa.urdf 0.08 0.25
```

After `Machine approach TCP` appears, send the finger trajectory and inspect
the result. A free-space closure check can use 5 mm for both fingers. Each
position is absolute from the open position.

```bash
ros2 action send_goal /iiwa/gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [iiwa_upper_finger_joint, iiwa_lower_finger_joint], points: [{positions: [0.010, 0.006], time_from_start: {sec: 2}}]}}'
ros2 topic echo /iiwa/gripper_controller/controller_state --once

ros2 control load_controller -c /iiwa/controller_manager \
  --set-state inactive gripper_force_controller &&
ros2 control switch_controllers -c /iiwa/controller_manager --strict \
  --deactivate gripper_controller --activate gripper_force_controller &&
ros2 topic pub --once /iiwa/gripper_force_controller/commands \
  std_msgs/msg/Float64MultiArray '{data: [0.40, 0.60]}'
```

After the fingers settle, send the final force command:

```bash
ros2 topic pub --once /iiwa/gripper_force_controller/commands \
  std_msgs/msg/Float64MultiArray '{data: [0.90, 1.10]}'
```

Once the grasp settles, start the measurement in one shell and wait for
`Baseline captured`. Call the extraction service from another shell.

```bash
ros2 run cartridge_sim measure_extraction.py --ros-args -p use_sim_time:=true
```

```bash
ros2 service call /iiwa/test_extraction std_srvs/srv/Trigger '{}'
```

The trigger accepts one pull per run. If a force publication waits for a
subscriber, check that the force controller has been loaded and activated in
the current run. A trajectory result confirms joint tracking within its
configured tolerance. Look at finger position and force together to assess
contact, and compare cartridge and TCP displacement to confirm transport.

### Reproduce the diagnostic comparisons

- **Finger tracking away from contact.** Launch with `open_gripper:=true` in
  position mode for the upright test, then repeat with
  `command_interface:=effort machine_pregrasp_demo:=true open_gripper:=true`.
  Send the same finger action with `positions: [0.005, 0.005]`. After settling,
  check `reference.positions`, `feedback.positions` and `output.effort` on
  `/iiwa/gripper_controller/controller_state`. Repeat at the handle with
  `machine_approach_demo:=true`. Both fingers held 5 mm with the effort-output
  PID. The horizontal no-contact force commands were about −0.098 and +0.098 N.
- **First contact.** At the handle, try `[0.010, 0.006]` m, then
  `[0.011, 0.007]` m in a separate contact test. We observed an opening near
  34 mm and higher closing effort at the second setpoint, which requested
  32 mm of opening. The action exceeded its goal tolerance. A sample after
  an abort may show a new hold reference. Restart before the extraction run.
- **Open-finger control.** Start the manual approach with
  `extraction_distance_mm:=32.0`. After arrival, command `[0.0, 0.0]` m,
  verify both finger positions, and call `/iiwa/test_extraction` while
  keeping `gripper_controller` active. The flange returned to 47.93 mm
  from the approach start against a 48.00 mm reference.
- **Force comparison.** With the fingers at the handle, the first force
  trial used `[0.10, 0.30]` N. The opening stabilized near 34 mm, but the
  cartridge stayed seated during the pull. The later tests used
  `[0.40, 0.60]` N followed by `[0.90, 1.10]` N. With guide friction
  configured to 0.12, the synchronized pose measurements confirmed travel
  of the cartridge and quantified relative drift.
- **Reachability comparison.** The offline IK check with an 80 mm TCP uses
  the original station at Y offset 0 and the current station at offset
  0.25 m. To check intermediate points through the nominal handle, repeat
  the checker with offsets 0.25, 0.27, 0.29, 0.31 and 0.33 m. The original
  position yielded no in-limit frontal pregrasp in the tested seeds.

## Design and verification sequence

| Step | Course topics and evidence |
| --- | --- |
| Workshop | Workspace, packages, Docker, colcon, SDF, launch arguments and ROS–Gazebo integration. Observe advancing simulation time. |
| Mobile base | URDF/Xacro, differential drive, odometry, TF2, LiDAR, QoS, RViz and rosbag2. Observe scans and verify the frame chain while the base moves. |
| Navigation | SLAM Toolbox, map saving, exploration, AMCL, Nav2 lifecycle, Behavior Trees and costmaps. Map the workshop and send a navigation action goal around the island. |
| Manipulation | KDL kinematics and dynamics, Cartesian trajectories, ros2_control and effort commands. Measure tracking error with and without a cartridge. |
| Perception and docking | Camera calibration, fiducial pose estimation in a dedicated exercise and markerless pose estimation in the mission. Measure docking error before and after visual correction. |
| Mission | Topics for sensor and state streams, a custom readiness service, and actions for navigation, docking and replacement. Verify feedback, cancellation and recovery with repeatable scenarios. |

On the development PC, simulation time advanced on `/clock`, the carrier moved
forward on command, and RViz displayed LiDAR returns using the odometry and
sensor transforms. The mapping, AMCL and navigation workflow was exercised
on the development PC.
