# Collaborative Cartridge Replacement

A differential-drive robot delivers a spare cartridge to a machine. A fixed arm
moves the spent cartridge into an empty tray slot and installs the spare. The
mobile robot leaves only once the arm clears the transfer area. A successful
mission ends with the spare seated, the spent cartridge on the tray, and the
mobile robot back at its base.

## Current milestone

The workshop runs in Gazebo with a differential-drive carrier, a two-slot tray,
and a simulated 2D LiDAR. The spent cartridge is staged in the machine and the
spare is fixed to the tray for the drive test. The arm, grasping, autonomous
navigation and mission coordination are planned.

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

Extract the project archive into a directory of your choice and open a terminal
at its root. That directory contains this README, `ros2_docker/` and `src/`.
The GitHub clone command will be added when the repository is published.

```bash
cd ros2_docker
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
sensor transforms. SLAM and navigation have yet to be exercised.
