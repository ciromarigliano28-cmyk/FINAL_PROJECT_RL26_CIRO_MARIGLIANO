"""Start one workshop and exercise docking-to-pickup coordination."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('placement_speed_scale', default_value='1.2',
                              description='Time scaling for transfer, centering and descent (0.5 to 1.25)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'dock_trial.launch.py'])),
            launch_arguments={
                'rviz': LaunchConfiguration('rviz'),
                'hold_exchange': 'true',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'machine_extraction_trial.launch.py'])),
            launch_arguments={
                'start_workshop': 'false',
                'wait_for_dock': 'true',
                'placement_speed_scale': LaunchConfiguration('placement_speed_scale'),
            }.items(),
        ),
    ])
