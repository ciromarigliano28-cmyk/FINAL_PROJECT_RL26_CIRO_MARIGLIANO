# Collaborative Cartridge Replacement

A differential-drive robot delivers a spare cartridge to a machine. A fixed arm
moves the spent cartridge into an empty tray slot and installs the spare. The
mobile robot leaves only once the arm clears the transfer area. A successful
mission ends with the spare seated, the spent cartridge on the tray, and the
mobile robot back at its base.

## Current milestone

The workshop runs in Gazebo with a differential-drive carrier, a two-slot tray,
and a simulated 2D LiDAR. The spent cartridge is staged in the machine and the
spare is fixed to the tray for drive tests. The carrier can build a map,
localize with AMCL and navigate around the storage island. Markerless visual docking and recovery after an injected interruption
of pose estimates have been demonstrated in Gazebo. Arm integration, grasping
and mission coordination are pending.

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

Inside the container, run `ls /home/user/ros2_ws/src`. The expected entry is
`cartridge_sim`. This confirms the project source is visible in the workspace.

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
