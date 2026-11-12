"""Start the workshop and bridge simulation time and mobile base topics."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    gz_args = LaunchConfiguration('gz_args')
    return LaunchDescription([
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
            remappings=[('/carrier/tf', '/tf')],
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
