"""Bring up the workshop and run one automated visual docking trial."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hold_exchange', default_value='false'),
        DeclareLaunchArgument('inject_loss', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'rviz_profile', default_value='minimal', choices=['minimal', 'debug', 'full'],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cartridge_sim'), 'launch', 'dock_perception.launch.py',
            ])),
            launch_arguments={
                'rviz': LaunchConfiguration('rviz'),
                'rviz_profile': LaunchConfiguration('rviz_profile'),
                'validate_pose': 'true',
            }.items(),
        ),
        Node(
            package='cartridge_sim',
            executable='dock_trial.py',
            parameters=[{
                'use_sim_time': True,
                'hold_exchange': ParameterValue(LaunchConfiguration('hold_exchange'), value_type=bool),
                'inject_loss': ParameterValue(LaunchConfiguration('inject_loss'), value_type=bool),
            }],
            output='screen',
        ),
    ])
