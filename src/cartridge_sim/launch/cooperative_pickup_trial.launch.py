"""Start one workshop and exercise docking-to-pickup coordination."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('docking_speed_scale', default_value=LaunchConfiguration('motion_speed_scale'),
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0'],
                              description='Carrier navigation and docking speed, independent of arm'),
        DeclareLaunchArgument('arm_speed_scale', default_value=LaunchConfiguration('motion_speed_scale'),
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0', '2.25', '2.5', '2.75', '3.0'],
                              description='Arm trajectory speed; values above 1.75 are experimental'),
        DeclareLaunchArgument('navigation_timeout_sim', default_value='120.0'),
        DeclareLaunchArgument('continuous_descent', default_value='true',
                              description='Continuous feedback descent; false restores 5 mm steps'),
        DeclareLaunchArgument('payload_compensation', default_value='false',
                              description='Enable gravity-only payload trial after verified lift'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('placement_speed_scale', default_value='1.2',
                              description='Time scaling for transfer, centering and descent (0.5 to 1.25)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'dock_trial.launch.py'])),
            launch_arguments={'motion_speed_scale': LaunchConfiguration('docking_speed_scale'),
                'rviz': LaunchConfiguration('rviz'),
                'hold_exchange': 'true',
                'navigation_timeout_sim': LaunchConfiguration('navigation_timeout_sim'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'machine_extraction_trial.launch.py'])),
            launch_arguments={'motion_speed_scale': LaunchConfiguration('arm_speed_scale'),
                'continuous_descent': LaunchConfiguration('continuous_descent'),
                'payload_compensation': LaunchConfiguration('payload_compensation'),
                'start_workshop': 'false',
                'wait_for_dock': 'true',
                'placement_speed_scale': LaunchConfiguration('placement_speed_scale'),
            }.items(),
        ),
    ])
