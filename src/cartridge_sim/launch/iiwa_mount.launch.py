"""Mount the iiwa in the workshop and bring up its joint interfaces."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def mount_arm(context):
    # The delayed spawn/spawner callbacks run after the include scope
    # has closed. Resolve the configuration of this arm here.
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return IfCondition(value(name)).evaluate(context)

    share = FindPackageShare('cartridge_sim')
    model = PathJoinSubstitution([share, 'urdf', 'workshop_iiwa.urdf.xacro'])
    mode = value('command_interface')
    cycle_mode = flag('cycle_mode')
    namespace = value('arm_namespace')
    arm_prefix = f'{namespace}_'
    controller_manager = f'/{namespace}/controller_manager'
    controller_config = value('controller_config')
    effort_mode = PythonExpression(["'", mode, "' == 'effort'"])
    description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' "', model, '" command_interface:=', mode,
            ' open_gripper:=', value('open_gripper'),
            ' industrial_gripper:=', value('industrial_gripper'),
            ' arm_namespace:=', namespace, ' arm_prefix:=', arm_prefix,
            ' mount_xyz:="', value('mount_xyz'), '"',
            ' mount_rpy:="', value('mount_rpy'), '"',
            ' controller_config:="', controller_config, '"',
        ]),
        value_type=str,
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=namespace,
        arguments=[
            '-world', 'workshop', '-name', value('arm_model'),
            '-topic', f'/{namespace}/robot_description',
        ],
        output='screen',
    )
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=[
            'joint_state_broadcaster',
            PythonExpression([
                "'effort_controller' if '", mode,
                "' == 'effort' else 'arm_trajectory_controller'",
            ]),
            '-c', controller_manager, '--controller-manager-timeout', '30',
            '--service-call-timeout', '4',
        ],
        condition=IfCondition(value('start_controllers')),
        output='screen',
    )

    effort_hold = Node(
        package='cartridge_sim',
        executable='iiwa_effort_hold',
        namespace=namespace,
        condition=IfCondition(effort_mode),
        parameters=[{
            'robot_description': description,
            'use_sim_time': True,
            'arm_prefix': arm_prefix,
            'cycle_mode': cycle_mode,
            'rapid_cycle': flag('rapid_cycle'),
            'motion_speed_scale': float(value('motion_speed_scale')),
            'placement_speed_scale': float(value('placement_speed_scale')),
            'extraction_distance_mm': float(value('extraction_distance_mm')),
            'extraction_kp': float(value('extraction_kp')),
            'machine_approach_demo': flag('machine_approach_demo'),
            'machine_pregrasp_demo': flag('machine_pregrasp_demo'),
            'cartesian_demo': flag('cartesian_demo'),
        }],
        output='screen',
    )

    gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='cycle_gripper_spawner' if cycle_mode else None,
        namespace=namespace,
        arguments=[
            'gripper_controller', '-c', controller_manager,
            '--controller-manager-timeout', '30', '--service-call-timeout', '4',
        ],
        condition=IfCondition(value('open_gripper')),
        output='screen',
    )
    force_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='cycle_force_spawner',
        namespace=namespace,
        arguments=[
            'gripper_force_controller', '-c', controller_manager, '--inactive',
            '--param-file', controller_config, '--controller-manager-timeout', '30',
            '--service-call-timeout', '4',
        ],
        output='screen',
    )

    def failed(message):
        actions = [LogInfo(msg=message)]
        if cycle_mode:
            actions.append(EmitEvent(event=Shutdown(reason=message)))
        return actions

    def after_controllers(event, context):
        if context.is_shutdown:
            return []
        if event.returncode == 0:
            return [gripper_spawner] if cycle_mode else [effort_hold, gripper_spawner]
        return failed(f'Failed to activate the arm controllers for {namespace}.')

    def after_spawn(event, context):
        if context.is_shutdown:
            return []
        if event.returncode == 0:
            return [] if cycle_mode else [spawner]
        return failed(f'Failed to spawn {namespace} in the workshop.')

    def after_gripper(event, context):
        if context.is_shutdown:
            return []
        if event.returncode == 0:
            return [force_spawner]
        return failed(f'Failed to activate the gripper controller for {namespace}.')

    def after_force_controller(event, context):
        if not context.is_shutdown and event.returncode != 0:
            return failed(f'Failed to configure the gripper force controller for {namespace}.')
        return []

    def effort_hold_exited(event, context):
        if not context.is_shutdown:
            return failed(f'{namespace} torque hold exited with code {event.returncode}.')
        return []

    cycle_handlers = []
    if cycle_mode:
        cycle_handlers = [
            RegisterEventHandler(OnProcessExit(target_action=effort_hold, on_exit=effort_hold_exited)),
            RegisterEventHandler(OnProcessExit(target_action=gripper_spawner, on_exit=after_gripper)),
            RegisterEventHandler(OnProcessExit(target_action=force_spawner, on_exit=after_force_controller)),
        ]

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'workshop.launch.py'])
            ),
            condition=IfCondition(value('start_workshop')),
            launch_arguments={'gz_args': value('gz_args')}.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            remappings=[('joint_states', 'joint_state_broadcaster/joint_states')],
            parameters=[{'robot_description': description, 'use_sim_time': True}],
            output='screen',
        ),
        # The nominal seated cartridge origin and grip center match workshop.sdf.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_socket_transform',
            namespace=namespace,
            condition=IfCondition(value('publish_machine_frames')),
            arguments=[
                '--x', '3.5', '--y', '0.886658', '--z', '0.86',
                '--frame-id', 'world', '--child-frame-id', 'machine_socket',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_nominal_handle_transform',
            namespace=namespace,
            condition=IfCondition(value('publish_machine_frames')),
            arguments=[
                '--y', '-0.006658', '--z', '0.180', '--roll', '3.141592653589793',
                '--frame-id', 'machine_socket', '--child-frame-id', 'machine_nominal_handle',
            ],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='machine_pregrasp_transform',
            namespace=namespace,
            condition=IfCondition(value('publish_machine_frames')),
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
            namespace=namespace,
            arguments=[
                '--z', '0.08',
                '--frame-id', f'{arm_prefix}tool0', '--child-frame-id', value('tcp_frame'),
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='spent_filter_pose_bridge',
            condition=IfCondition(value('machine_approach_demo')),
            arguments=[
                '/model/spent_filter/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            ],
            remappings=[('/model/spent_filter/pose', '/iiwa/test/spent_filter_pose')],
        ),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_controllers)),
        *cycle_handlers,
        spawn,
        *([effort_hold, spawner] if cycle_mode else []),
    ]


def generate_launch_description():
    share = FindPackageShare('cartridge_sim')
    return LaunchDescription([
        DeclareLaunchArgument('motion_speed_scale', default_value='1.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0', '2.25', '2.5', '2.75', '3.0'],
                              description='Robot motion speed multiplier; 1.0 restores baseline'),
        DeclareLaunchArgument('arm_namespace', default_value='iiwa'),
        DeclareLaunchArgument('arm_model', default_value='workshop_iiwa'),
        DeclareLaunchArgument('mount_xyz', default_value='3.5 0.15 0.70'),
        DeclareLaunchArgument('mount_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('tcp_frame', default_value='gripper_tcp'),
        DeclareLaunchArgument('rapid_cycle', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('cycle_mode', default_value='false'),
        DeclareLaunchArgument('publish_machine_frames', default_value='true'),
        DeclareLaunchArgument('controller_config', default_value=PathJoinSubstitution(
            [share, 'config', 'iiwa_mount_controllers.yaml'])),
        DeclareLaunchArgument('command_interface', default_value='position',
                              choices=['position', 'effort']),
        DeclareLaunchArgument('open_gripper', default_value='false'),
        DeclareLaunchArgument('industrial_gripper', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('placement_speed_scale', default_value='1.0'),
        DeclareLaunchArgument('extraction_distance_mm', default_value='32.0'),
        DeclareLaunchArgument('extraction_kp', default_value='18.0'),
        DeclareLaunchArgument('machine_approach_demo', default_value='false'),
        DeclareLaunchArgument('machine_pregrasp_demo', default_value='false'),
        DeclareLaunchArgument('cartesian_demo', default_value='false'),
        DeclareLaunchArgument('start_workshop', default_value='true'),
        DeclareLaunchArgument('start_controllers', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        OpaqueFunction(function=mount_arm),
    ])
