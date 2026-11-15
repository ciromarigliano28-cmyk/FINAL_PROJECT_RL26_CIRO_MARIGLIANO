"""Run and measure the partial machine cartridge extraction trial."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('extraction_distance_mm', default_value='32.0'),
        DeclareLaunchArgument('extraction_kp', default_value='18.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cartridge_sim'), 'launch', 'iiwa_mount.launch.py',
            ])),
            launch_arguments={
                'command_interface': 'effort',
                'machine_approach_demo': 'true',
                'open_gripper': 'true',
                'extraction_distance_mm': LaunchConfiguration('extraction_distance_mm'),
                'extraction_kp': LaunchConfiguration('extraction_kp'),
            }.items(),
        ),
        Node(
            package='cartridge_sim',
            executable='measure_extraction.py',
            parameters=[{
                'use_sim_time': True,
                'automatic': True,
                'extraction_distance_mm': ParameterValue(
                    LaunchConfiguration('extraction_distance_mm'), value_type=float
                ),
            }],
            output='screen',
        ),
    ])
