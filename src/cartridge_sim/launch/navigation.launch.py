"""Run the workshop, localization, and the Nav2 navigation servers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
import tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare


def scaled_navigation(context):
    scale = float(LaunchConfiguration('motion_speed_scale').perform(context))
    if not 1.0 <= scale <= 2.0:
        raise ValueError('motion_speed_scale must be within [1.0, 2.0]')
    source = Path(get_package_share_directory('cartridge_sim')) / 'config/navigation.yaml'
    parameters = yaml.safe_load(source.read_text())
    controller = parameters['controller_server']['ros__parameters']['FollowPath']
    for key in ('max_vel_x', 'max_speed_xy', 'max_vel_theta', 'acc_lim_x',
                'decel_lim_x', 'acc_lim_theta', 'decel_lim_theta'):
        controller[key] *= scale
    behavior = parameters['behavior_server']['ros__parameters']
    for key in ('max_rotational_vel', 'rotational_acc_lim'):
        behavior[key] *= scale
    smoother = parameters['velocity_smoother']['ros__parameters']
    for key in ('max_velocity', 'min_velocity', 'max_accel', 'max_decel'):
        smoother[key] = [value * scale for value in smoother[key]]
    with tempfile.NamedTemporaryFile(mode='w', prefix='cartridge_navigation_', suffix='.yaml', delete=False) as output:
        yaml.safe_dump(parameters, output)
        params_path = output.name
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
        launch_arguments={'use_sim_time': 'true', 'params_file': params_path}.items())]


def generate_launch_description():
    simulation = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('start_workshop', default_value='true'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([
            simulation, 'maps', 'workshop_slam.yaml'])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                simulation, 'launch', 'localization.launch.py',
            ])),
            launch_arguments={'command_topic': '/cmd_vel',
                              'map': LaunchConfiguration('map'),
                              'start_workshop': LaunchConfiguration('start_workshop')}.items(),
        ),
        OpaqueFunction(function=scaled_navigation),
    ])
