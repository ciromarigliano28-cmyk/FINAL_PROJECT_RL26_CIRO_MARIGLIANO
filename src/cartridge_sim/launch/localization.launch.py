"""Start the workshop and localize the carrier against a saved map."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulation = FindPackageShare('cartridge_sim')
    nav2 = FindPackageShare('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('start_workshop', default_value='true'),
        DeclareLaunchArgument('command_topic', default_value='/carrier/cmd_vel'),
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([
                simulation, 'maps', 'workshop_slam.yaml',
            ]),
            description='Path to the occupancy map YAML.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                simulation, 'launch', 'workshop.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('start_workshop')),
            launch_arguments={
                'slam': 'false',
                'command_topic': LaunchConfiguration('command_topic'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav2, 'launch', 'localization_launch.py',
            ])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': PathJoinSubstitution([
                    simulation, 'config', 'localization.yaml',
                ]),
                'use_sim_time': 'true',
                'autostart': 'true',
            }.items(),
        ),
    ])
