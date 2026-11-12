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
localize with AMCL and navigate around the storage island. Visual docking,
the arm, grasping and mission coordination are planned.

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

To build and launch the workshop:

```bash
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch cartridge_sim workshop.launch.py
```

`colcon` installs the package, including the world and launch file. Sourcing
the workspace makes the package visible to ROS 2. The launch starts Gazebo and
the bridge for simulation time, drive commands, odometry, LiDAR and TF.

### 4. Check the result

With the launch still running, open a second host terminal:

```bash
cd ~/Desktop/collaborative_cartridge_replacement/ros2_docker
./docker_connect.sh collaborative_cartridge_replacement_sim
cd /home/user/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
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

In a second shell in the same container, install the keyboard node if missing
(`sudo apt-get update` followed by
`sudo apt-get install -y ros-humble-teleop-twist-keyboard`), then run:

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
