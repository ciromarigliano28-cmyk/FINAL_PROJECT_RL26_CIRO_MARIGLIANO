"""Run the workshop, localization, and the Nav2 navigation servers."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulation = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                simulation, 'launch', 'localization.launch.py',
            ])),
            launch_arguments={'command_topic': '/cmd_vel'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py',
            ])),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': PathJoinSubstitution([
                    simulation, 'config', 'navigation.yaml',
                ]),
            }.items(),
        ),
    ])
