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
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('navigation_timeout_sim', default_value='120.0'),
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
            launch_arguments={'motion_speed_scale': LaunchConfiguration('motion_speed_scale'),
                'rviz': LaunchConfiguration('rviz'),
                'rviz_profile': LaunchConfiguration('rviz_profile'),
                'validate_pose': 'true',
                'phase_controlled': 'true',
            }.items(),
        ),
        Node(
            package='cartridge_sim',
            executable='dock_trial.py',
            parameters=[{
                'use_sim_time': True,
                'motion_speed_scale': ParameterValue(LaunchConfiguration('motion_speed_scale'), value_type=float),
                'navigation_timeout_sim': ParameterValue(
                    LaunchConfiguration('navigation_timeout_sim'), value_type=float),
                'hold_exchange': ParameterValue(LaunchConfiguration('hold_exchange'), value_type=bool),
                'inject_loss': ParameterValue(LaunchConfiguration('inject_loss'), value_type=bool),
            }],
            output='screen',
        ),
    ])
