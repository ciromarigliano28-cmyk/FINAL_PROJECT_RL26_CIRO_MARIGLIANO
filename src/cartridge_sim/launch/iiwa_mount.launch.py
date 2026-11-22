"""Mount the iiwa in the workshop and bring up its joint interfaces."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('cartridge_sim')
    model = PathJoinSubstitution([share, 'urdf', 'workshop_iiwa.urdf.xacro'])
    mode = LaunchConfiguration('command_interface')
    effort_mode = PythonExpression(["'", mode, "' == 'effort'"])
    description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' "', model, '" command_interface:=', mode,
            ' open_gripper:=', LaunchConfiguration('open_gripper'),
        ]),
        value_type=str,
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'workshop', '-name', 'workshop_iiwa',
            '-topic', '/iiwa/robot_description',
        ],
        output='screen',
    )
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            PythonExpression([
                "'effort_controller' if '", mode,
                "' == 'effort' else 'arm_trajectory_controller'",
            ]),
            '-c', '/iiwa/controller_manager', '--controller-manager-timeout', '30',
        ],
        condition=IfCondition(LaunchConfiguration('start_controllers')),
        output='screen',
    )

    effort_hold = Node(
        package='cartridge_sim',
        executable='iiwa_effort_hold',
        namespace='iiwa',
        condition=IfCondition(effort_mode),
        parameters=[{
            'robot_description': description,
            'use_sim_time': True,
                'motion_speed_scale': ParameterValue(LaunchConfiguration('motion_speed_scale'), value_type=float),
            'placement_speed_scale': ParameterValue(
                LaunchConfiguration('placement_speed_scale'), value_type=float
            ),
            'extraction_distance_mm': ParameterValue(
                LaunchConfiguration('extraction_distance_mm'), value_type=float
            ),
            'extraction_kp': ParameterValue(
                LaunchConfiguration('extraction_kp'), value_type=float
            ),
            'machine_approach_demo': ParameterValue(
                LaunchConfiguration('machine_approach_demo'), value_type=bool
            ),
            'machine_pregrasp_demo': ParameterValue(
                LaunchConfiguration('machine_pregrasp_demo'), value_type=bool
            ),
            'cartesian_demo': ParameterValue(
                LaunchConfiguration('cartesian_demo'), value_type=bool
            ),
        }],
        output='screen',
    )

    gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller', '-c', '/iiwa/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        condition=IfCondition(LaunchConfiguration('open_gripper')),
        output='screen',
    )

    def after_controllers(event, _context):
        if event.returncode == 0:
            return [effort_hold, gripper_spawner]
        return [LogInfo(msg='Failed to activate the iiwa controllers.')]

    def after_spawn(event, _context):
        if event.returncode == 0:
            return [spawner]
        return [LogInfo(msg='Failed to spawn workshop_iiwa in the workshop.')]

    return LaunchDescription([
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0', '2.25', '2.5', '2.75', '3.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('command_interface', default_value='position',
                              choices=['position', 'effort']),
        DeclareLaunchArgument('open_gripper', default_value='false'),
        DeclareLaunchArgument('placement_speed_scale', default_value='1.0'),
        DeclareLaunchArgument('extraction_distance_mm', default_value='32.0'),
        DeclareLaunchArgument('extraction_kp', default_value='18.0'),
        DeclareLaunchArgument('machine_approach_demo', default_value='false'),
        DeclareLaunchArgument('machine_pregrasp_demo', default_value='false'),
        DeclareLaunchArgument('cartesian_demo', default_value='false'),
        DeclareLaunchArgument('start_workshop', default_value='true'),
        DeclareLaunchArgument('start_controllers', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'workshop.launch.py'])
            ),
            condition=IfCondition(LaunchConfiguration('start_workshop')),
            launch_arguments={'motion_speed_scale': LaunchConfiguration('motion_speed_scale'), 'gz_args': LaunchConfiguration('gz_args')}.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='iiwa',
            remappings=[('joint_states', 'joint_state_broadcaster/joint_states')],
            parameters=[{'robot_description': description, 'use_sim_time': True}],
            output='screen',
        ),
        # The nominal seated cartridge origin and grip center match workshop.sdf.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_socket_transform',
            arguments=[
                '--x', '3.5', '--y', '0.886658', '--z', '0.86',
                '--frame-id', 'world', '--child-frame-id', 'machine_socket',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_nominal_handle_transform',
            arguments=[
                '--y', '-0.006658', '--z', '0.180', '--roll', '3.141592653589793',
                '--frame-id', 'machine_socket', '--child-frame-id', 'machine_nominal_handle',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_pregrasp_transform',
            arguments=[
                '--z', '-0.08',
                '--frame-id', 'machine_nominal_handle', '--child-frame-id', 'machine_pregrasp',
            ],
        ),
        # Candidate grasp point, 80 mm forward of the flange.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gripper_tcp_transform',
            arguments=[
                '--z', '0.08',
                '--frame-id', 'iiwa_tool0', '--child-frame-id', 'gripper_tcp',
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='spent_filter_pose_bridge',
            condition=IfCondition(LaunchConfiguration('machine_approach_demo')),
            arguments=[
                '/model/spent_filter/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            ],
            remappings=[('/model/spent_filter/pose', '/iiwa/test/spent_filter_pose')],
        ),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_controllers)),
        spawn,
    ])
