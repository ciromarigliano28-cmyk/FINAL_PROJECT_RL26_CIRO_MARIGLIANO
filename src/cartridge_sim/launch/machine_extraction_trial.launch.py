"""Run and measure the vertical machine cartridge pickup trial."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_workshop', default_value='true'),
        DeclareLaunchArgument('wait_for_dock', default_value='false'),
        DeclareLaunchArgument('placement_speed_scale', default_value='1.0'),
        DeclareLaunchArgument('extraction_distance_mm', default_value='80.0'),
        DeclareLaunchArgument('extraction_kp', default_value='18.0'),
        DeclareLaunchArgument('pickup_lift', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cartridge_sim'), 'launch', 'iiwa_mount.launch.py',
            ])),
            launch_arguments={
                'command_interface': 'effort',
                'start_workshop': LaunchConfiguration('start_workshop'),
                'machine_approach_demo': 'true',
                'open_gripper': 'true',
                'extraction_distance_mm': LaunchConfiguration('extraction_distance_mm'),
                'extraction_kp': LaunchConfiguration('extraction_kp'),
                'placement_speed_scale': LaunchConfiguration('placement_speed_scale'),
            }.items(),
        ),
        Node(
            package='cartridge_sim',
            executable='measure_extraction.py',
            parameters=[{
                'use_sim_time': True,
                'automatic': True,
                'wait_for_dock': ParameterValue(LaunchConfiguration('wait_for_dock'), value_type=bool),
                'pickup_lift': ParameterValue(LaunchConfiguration('pickup_lift'), value_type=bool),
                'extraction_distance_mm': ParameterValue(
                    LaunchConfiguration('extraction_distance_mm'), value_type=float
                ),
            }],
            output='screen',
        ),
    ])
