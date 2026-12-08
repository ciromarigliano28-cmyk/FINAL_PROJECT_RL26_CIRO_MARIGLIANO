"""Start the complete two-station cartridge cycle in a single Fortress world."""

import math
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cartridge_cycle.appearance import style_workshop
from cartridge_cycle.layout import CARTRIDGE_MODELS, DOCK_STANDOFF, STATIONS
from cartridge_cycle.layout import make_world, numbers


def setup(context):
    share = Path(get_package_share_directory('cartridge_sim'))
    directory = TemporaryDirectory(prefix='cartridge_cycle_')
    files = Path(directory.name)

    def value(name):
        return LaunchConfiguration(name).perform(context)

    def include(name, **arguments):
        return GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / f'{name}.launch.py')),
            launch_arguments=arguments.items())])

    def cleanup(_context):
        directory.cleanup()

    physics_step = float(value('physics_step'))
    real_time_factor = float(value('real_time_factor'))
    tree = make_world(share / 'worlds/workshop.sdf',
                      physics_step=physics_step, real_time_factor=real_time_factor)
    style_workshop(tree.find('world'), share / 'assets' / 'industrial')
    inertial = tree.find("world/model[@name='spent_filter']/link/inertial")
    payload = {
        'cartridge_mass': float(inertial.findtext('mass')),
        'cartridge_com': [float(value) for value in inertial.findtext('pose').split()[:3]],
    }
    world = files / 'industrial.sdf'
    tree.write(world, encoding='utf-8', xml_declaration=True)
    mapping = value('mapping') == 'true'
    map_path = None
    world_from_map = [0.0, 0.0, 0.0]
    if not mapping:
        saved_map = value('map').strip()
        map_path = Path(saved_map).expanduser().resolve()
        if not map_path.is_file():
            raise ValueError(f'Map YAML does not exist: {map_path}')
        world_from_map = yaml.safe_load(map_path.read_text()).get('world_from_map', world_from_map)
        if len(world_from_map) != 3 or not all(math.isfinite(v) for v in world_from_map):
            raise ValueError('world_from_map must contain finite x, y and yaw')
    stamp = {'use_sim_time': True}
    docking_scale = float(value('docking_speed_scale'))
    exchange_mode = value('exchange_mode')
    command_topic = '/carrier/cmd_vel' if mapping else '/carrier/cycle_cmd_vel'
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        LogInfo(msg='Industrial SLAM mapping enabled' if mapping
                else f'Nav2 map: {map_path} | exchange_mode: {exchange_mode}'),
        include('workshop', world=str(world), gz_args=value('gz_args'),
                command_topic=command_topic, slam='true' if mapping else 'false'),
        *([] if mapping else [
            include('navigation', start_workshop='false', map=str(map_path),
                    motion_speed_scale=value('docking_speed_scale')),
            Node(package='tf2_ros', executable='static_transform_publisher', name='workshop_map',
                 arguments=['--x', str(world_from_map[0]), '--y', str(world_from_map[1]),
                            '--yaw', str(world_from_map[2]),
                            '--frame-id', 'world', '--child-frame-id', 'map']),
        ]),
        *([] if (not mapping and exchange_mode == 'flyby') else [
            Node(package='cartridge_sim', executable='dock_perception.py',
                 parameters=[stamp, {'phase_controlled': True, 'publish_transfer_frames': False,
                                     'dock_standoff': DOCK_STANDOFF}], output='screen'),
        ]),
        Node(package='rviz2', executable='rviz2', name='industrial_rviz',
             arguments=['-d', str(share / 'config/industrial_cycle.rviz')], parameters=[stamp],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]
    models = ('carrier', *CARTRIDGE_MODELS)
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='cycle_pose_bridge',
        arguments=[f'/model/{name}/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V' for name in models],
        remappings=[(f'/model/{name}/pose', f'/cycle/poses/{name}') for name in models],
        output='screen'))

    controller_template = (share / 'config/iiwa_mount_controllers.yaml').read_text()
    # Fortress installs its plugin arguments in a shared rcl context. Both
    # plugins need the settings for both namespaces, including late controllers.
    controllers = {}
    for station in STATIONS.values():
        namespace = station.namespace
        parsed = yaml.safe_load(
            controller_template.replace('/iiwa/', f'/{namespace}/').replace('iiwa_', f'{namespace}_'))
        # Tune industrial gripper gains for 0.01 kg fingers at 100 Hz (dt=0.01 s):
        # ff_velocity_scale=0.40 matches the 0.40 N/(m/s) joint damping directly.
        gripper_params = parsed[f'/{namespace}/gripper_controller']['ros__parameters']
        for side in ('upper', 'lower'):
            joint = f'{namespace}_{side}_finger_joint'
            gripper_params['gains'][joint] = {
                'p': 35.0, 'i': 45.0, 'd': 0.25, 'i_clamp': 0.30, 'ff_velocity_scale': 0.40}
            gripper_params['constraints'][joint] = {'goal': 0.003}
        controllers.update(parsed)
    controller_config = files / 'industrial_controllers.yaml'
    controller_config.write_text(yaml.safe_dump(controllers, sort_keys=False))

    arm_mounts = []
    station_nodes = []
    spawners = []
    for station in STATIONS.values():
        namespace = station.namespace
        arm_mounts.append(include(
            'iiwa_mount', start_workshop='false', command_interface='effort',
            arm_model=namespace, arm_namespace=namespace, cycle_mode='true',
            rapid_cycle=value('rapid_cycle'), industrial_gripper='true',
            open_gripper='true', publish_machine_frames='false',
            mount_xyz=numbers(station.mount[:3]), mount_rpy=numbers((0, 0, station.mount[3])),
            tcp_frame=f'{namespace}_gripper_tcp', controller_config=str(controller_config),
            motion_speed_scale=value('arm_speed_scale')))
        spawners.append(f'/{namespace}/cycle_force_spawner')

        camera_config = files / f'{namespace}_camera.yaml'
        bridges = []
        for topic, ros_type, gz_type in (
                ('image_raw', 'sensor_msgs/msg/Image', 'ignition.msgs.Image'),
                ('camera_info', 'sensor_msgs/msg/CameraInfo', 'ignition.msgs.CameraInfo')):
            path = f'/{namespace}/overhead/{topic}'
            bridges.append({'ros_topic_name': path, 'gz_topic_name': path,
                            'ros_type_name': ros_type, 'gz_type_name': gz_type,
                            'direction': 'GZ_TO_ROS', 'lazy': True})
        camera_config.write_text(yaml.safe_dump(bridges))
        x, y, z, yaw = station.camera
        actions.extend([
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=namespace,
                 name='overhead_bridge', parameters=[{'config_file': str(camera_config),
                                                      'override_frame_id': station.optical_frame}]),
            Node(package='tf2_ros', executable='static_transform_publisher', namespace=namespace,
                 name='overhead_optical_transform',
                 arguments=['--x', str(x), '--y', str(y), '--z', str(z), '--roll', str(math.pi),
                            '--yaw', str(yaw-math.pi/2), '--frame-id', 'world',
                            '--child-frame-id', station.optical_frame]),
        ])
        station_nodes.append(
            Node(package='cartridge_sim', executable='station_exchange.py', namespace=namespace,
                 parameters=[stamp, payload, {'station': station.name,
                                              'exchange_mode': exchange_mode,
                                              'rapid_cycle': value('rapid_cycle') == 'true',
                                              'industrial_gripper': True}], output='screen'))

    # Both controller managers share one Gazebo process and plugin loader.
    # Start kuka_1's station node immediately as kuka_2 begins spawning so kuka_1
    # pre-positions itself while the carrier navigates to the machine.
    followups = {
        spawners[0]: ([arm_mounts[1]] if mapping else [station_nodes[0], arm_mounts[1]]),
        spawners[1]: [LogInfo(msg='Both grippers configured and ready'),
                      *([] if mapping else [station_nodes[1]])],
    }

    def controllers_ready(event, context):
        if context.is_shutdown or event.returncode != 0:
            return []
        return followups[event.action.node_name]

    actions.extend([
        RegisterEventHandler(OnProcessExit(
            target_action=lambda action: isinstance(action, Node) and action.node_name in followups,
            on_exit=controllers_ready)),
        arm_mounts[0],
    ])
    if mapping:
        return actions
    actions.append(Node(package='cartridge_sim', executable='industrial_cycle.py', output='screen',
                        parameters=[stamp, {
                            'command_topic': command_topic, 'motion_speed_scale': docking_scale,
                            'exchange_mode': exchange_mode,
                            'dock_standoff': DOCK_STANDOFF,
                            'navigation_timeout_sim': float(value('navigation_timeout_sim')),
                            'max_cycles': int(value('max_cycles')),
                            'consume_seconds': float(value('consume_seconds')),
                            'recharge_seconds': float(value('recharge_seconds')),
                        }]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'exchange_mode', default_value='docking', choices=['docking', 'flyby'],
            description='docking: visual rib docking + anticipatory real-time arm tracking; '
                        'flyby: no docking, curved pass with real-time on-the-fly handover.'),
        DeclareLaunchArgument('rapid_cycle', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value='0.01', choices=['0.005', '0.01']),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument('mapping', default_value='false', choices=['true', 'false'],
                              description='Map the industrial scene with SLAM and manual driving.'),
        DeclareLaunchArgument(
            'map', default_value=str(Path(get_package_share_directory('cartridge_sim')) /
                                     'maps' / 'industrial_slam.yaml'),
            description='Saved SLAM map of the industrial workshop.'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='Show the Nav2 map and the three detection overlays.'),
        DeclareLaunchArgument('docking_speed_scale', default_value='1.5',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0']),
        DeclareLaunchArgument('arm_speed_scale', default_value='3.0',
                              choices=['1.0', '1.25', '1.5', '1.75', '2.0', '2.25', '2.5', '2.75', '3.0']),
        DeclareLaunchArgument('max_cycles', default_value='0',
                              description='0 runs continuously until shutdown. A positive value limits complete cycles.'),
        DeclareLaunchArgument('navigation_timeout_sim', default_value='120.0'),
        DeclareLaunchArgument('consume_seconds', default_value='0.0',
                              description='Simulation seconds. 0 adapts to the measured round trip.'),
        DeclareLaunchArgument('recharge_seconds', default_value='0.0',
                              description='Simulation seconds. 0 adapts to the measured round trip.'),
        OpaqueFunction(function=setup),
    ])
