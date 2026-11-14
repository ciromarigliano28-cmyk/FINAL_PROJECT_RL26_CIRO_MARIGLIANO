"""Start the workshop and bridge simulation time and mobile base topics."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    gz_args = LaunchConfiguration('gz_args')
    slam = LaunchConfiguration('slam')
    command_topic = LaunchConfiguration('command_topic')
    return LaunchDescription([
        DeclareLaunchArgument('command_topic', default_value='/carrier/cmd_vel'),
        DeclareLaunchArgument(
            'slam', default_value='false',
            description='Start SLAM Toolbox in mapping mode.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([
                FindPackageShare('cartridge_sim'), 'worlds', 'workshop.sdf',
            ]),
        ),
        DeclareLaunchArgument(
            'gz_args', default_value='-r',
            description='Gazebo flags. Use "-s -r" for headless execution.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py',
            ])),
            launch_arguments={'gz_args': [gz_args, ' "', world, '"']}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='workshop_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                '/carrier/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                '/carrier/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                '/carrier/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                '/carrier/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            ],
            remappings=[
                ('/carrier/tf', '/tf'),
                ('/carrier/cmd_vel', command_topic),
            ],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='dock_camera_bridge',
            arguments=[
                '/carrier/dock_camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/carrier/dock_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            ],
            parameters=[{'override_frame_id': 'carrier/base_link/dock_camera'}],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='carrier_dock_camera_transform',
            arguments=[
                '--x', '0.38', '--z', '0.43',
                '--roll', '-1.57079632679', '--yaw', '-1.57079632679',
                '--frame-id', 'base_link',
                '--child-frame-id', 'carrier/base_link/dock_camera',
            ],
        ),
        Node(
            condition=IfCondition(slam),
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[PathJoinSubstitution([
                FindPackageShare('cartridge_sim'), 'config', 'slam.yaml',
            ])],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='carrier_lidar_transform',
            arguments=[
                '--x', '0.31', '--z', '0.82',
                '--frame-id', 'base_link',
                '--child-frame-id', 'carrier/base_link/lidar',
            ],
        ),
    ])
