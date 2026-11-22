"""Run navigation and live docking perception with an optional RViz view."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    simulation = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('phase_controlled', default_value='false'),
        DeclareLaunchArgument(
            'dock_standoff', default_value='0.66',
            description='Desired base-to-rib-plane distance in meters.',
        ),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz.'),
        DeclareLaunchArgument(
            'rviz_profile', default_value='debug', choices=['minimal', 'debug', 'full'],
            description='RViz displays: minimal, debug, or full with the overlay enabled.',
        ),
        DeclareLaunchArgument(
            'validate_pose', default_value='false',
            description='Compare visual estimates with Gazebo model poses while stopped.',
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('validate_pose')),
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='dock_ground_truth_bridge',
            arguments=[
                '/world/workshop/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                '/model/carrier/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            ],
            remappings=[
                ('/world/workshop/pose/info', '/carrier/dock/static_truth'),
                ('/model/carrier/pose', '/carrier/dock/ground_truth'),
            ],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('validate_pose')),
            package='cartridge_sim',
            executable='check_dock_pose.py',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                simulation, 'launch', 'navigation.launch.py',
            ])),
            launch_arguments={'motion_speed_scale': LaunchConfiguration('motion_speed_scale')}.items(),
        ),
        Node(
            package='cartridge_sim',
            executable='dock_perception.py',
            parameters=[{
                'use_sim_time': True,
                'phase_controlled': ParameterValue(LaunchConfiguration('phase_controlled'), value_type=bool),
                'dock_standoff': ParameterValue(
                    LaunchConfiguration('dock_standoff'), value_type=float),
                'compare_upright': ParameterValue(
                    LaunchConfiguration('validate_pose'), value_type=bool),
            }],
            output='screen',
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('rviz')),
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([
                simulation, 'config', ['dock_', LaunchConfiguration('rviz_profile'), '.rviz'],
            ])],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
