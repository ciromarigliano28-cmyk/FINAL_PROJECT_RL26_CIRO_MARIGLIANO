#!/usr/bin/env python3
"""Execute the physical pick-and-place exchanges of one station."""

from collections import deque
import math
import time

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from cartridge_sim.action import ExchangeCartridges
from cartridge_sim.msg import (CartesianServoTarget, CartesianState,
                               CollabArmStatus, CollabCarrierState)
from cartridge_sim.srv import CartesianStatus, MoveCartesian, SetPayload
from cartridge_cycle.geometry import (CORNERS, axis_error, footprint, measured_carrier_seat, on_seat,
                                      rotation, stamp_ns, xyz, yaw_of)
from cartridge_cycle.layout import (BAY_FLOOR, CARTRIDGE_MODELS, CARRY_HEIGHT, CHARGED, HANDLE_OFFSET,
                                    SPENT, STATIONS, rotate_xy, wrap)
from cartridge_cycle.overhead import Projection, classify_snapshot, draw_snapshot
from cartridge_cycle.runtime import PoseFeedback, Stable, Wait, latest_message, odometry_stopped
from cartridge_cycle.vision_overlay import VisionOverlay


OPEN_INDUSTRIAL = -0.026
OPEN_LEGACY = -0.016
GRASP_EFFORT = (2.2, 2.2)
TRAVEL_CLEARANCE = 0.900
TRAVEL_RESERVE = 0.015
MAX_CARRY_HEIGHT = CARRY_HEIGHT + 0.035
HANDLE_BOX = np.array([(x, HANDLE_OFFSET[1] + y, HANDLE_OFFSET[2] + z)
                       for x in (-0.062, 0.062) for y in (-0.014, 0.014)
                       for z in (-0.012, 0.012)])


class StationExchange(Node):
    def __init__(self):
        super().__init__('station_exchange')
        self.rapid_cycle = self.declare_parameter('rapid_cycle', True).value
        self.industrial_gripper = self.declare_parameter('industrial_gripper', True).value
        self.exchange_mode = self.declare_parameter('exchange_mode', 'docking').value
        if self.exchange_mode not in ('docking', 'flyby'):
            raise ValueError(f'Unsupported exchange_mode: {self.exchange_mode}')
        self.open_pos = OPEN_INDUSTRIAL if self.industrial_gripper else OPEN_LEGACY
        self.station = STATIONS[self.declare_parameter('station', 'machine').value]
        ns = self.station.namespace
        if self.get_namespace() != f'/{ns}':
            raise ValueError(f'{self.station.name} must run in /{ns}')
        self.cartridge_mass = self.declare_parameter('cartridge_mass', 0.0).value
        self.cartridge_com = np.array(self.declare_parameter('cartridge_com', [0.0, 0.0, 0.0]).value)
        if (not 0.0 < self.cartridge_mass <= 1.0 or self.cartridge_com.shape != (3,)
                or not np.all(np.isfinite(self.cartridge_com))):
            raise ValueError('Invalid cartridge mass or centre of mass')

        self.wait = Wait(self)
        self.feedback = PoseFeedback(self, on_update=self.wait.notify)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.bridge = CvBridge()
        self.overhead = VisionOverlay(self, self.bridge, 'overhead/overlay', f'{self.station.name.title()} overhead')
        self.tcp_frame = f'{ns}_gripper_tcp'
        self.payload_frame = f'{ns}_open_gripper'
        self.fingers = [f'{ns}_{side}_finger_joint' for side in ('upper', 'lower')]
        self.arm_joints = [f'{ns}_joint_a{i}' for i in range(1, 8)]
        self.joint_samples = deque(maxlen=12)
        self.odom_samples = deque(maxlen=12)
        self.goal = None
        self.busy = self.fault = False
        self.arm_prepared = False
        self.preparing = False
        self.force_active = False
        self.releasing = False
        self.active_gripper_goal = None
        self.reference = None
        self.cartesian_state = None
        self.settled_stamp = 0
        self.dock_origin = None
        self.arm_from_world = None
        self.latest_cycle = 0
        self.carrier_collab = None
        self.carrier_collab_wall = 0.0
        self.collab_phase = 'IDLE'
        self.clear_to_depart = False
        self.carrier_released = False
        self.rec_lin_vel = 0.0
        self.rec_ang_vel = 0.0
        self.servo_engaged = False
        self.servo_target_fn = None
        self.anticipating_logged = False

        self.create_subscription(Odometry, '/carrier/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(CollabCarrierState, '/carrier/collab/state',
                                 self.on_carrier_collab, qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_state_broadcaster/joint_states',
                                 self.on_joints, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(CartesianState, 'cartesian_state', self.on_cartesian_state, latched)

        self.servo_pub = self.create_publisher(CartesianServoTarget, 'cartesian_servo_target', 1)
        self.collab_pub = self.create_publisher(CollabArmStatus, 'collab/status', 1)
        self.move_client = self.create_client(MoveCartesian, 'move_cartesian')
        self.status_client = self.create_client(CartesianStatus, 'cartesian_status')
        self.halt_client = self.create_client(Trigger, 'halt_cartesian')
        self.payload_client = self.create_client(SetPayload, 'set_payload')
        self.controllers = self.create_client(ListControllers, 'controller_manager/list_controllers')
        self.switch_client = self.create_client(SwitchController, 'controller_manager/switch_controller')
        self.gripper = ActionClient(self, FollowJointTrajectory,
                                    'gripper_controller/follow_joint_trajectory')
        self.force = self.create_publisher(Float64MultiArray, 'gripper_force_controller/commands', 1)
        self.server = ActionServer(self, ExchangeCartridges, 'exchange', self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=ReentrantCallbackGroup())
        self.collab_timer = self.create_timer(0.033, self.collab_tick,
                                              clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odom(self, message):
        self.odom_samples.append(message)
        self.wait.notify()

    def on_carrier_collab(self, message):
        self.carrier_collab = message
        self.carrier_collab_wall = time.monotonic()
        self.wait.notify()

    def world_to_arm(self, p_world, yaw_world, v_world=(0.0, 0.0, 0.0)):
        arm = self.arm_from_world
        axes = rotation(arm.rotation)
        arm_p = xyz(arm.translation) + axes @ np.asarray(p_world, dtype=float)
        arm_v = axes @ np.asarray(v_world, dtype=float)
        arm_yaw = wrap(float(yaw_world) + yaw_of(arm.rotation))
        return arm_p, arm_yaw, arm_v

    def publish_servo_world(self, p_world, yaw_world, v_world=(0.0, 0.0, 0.0), carrying=False):
        if self.arm_from_world is None:
            return
        arm_p, arm_yaw, arm_v = self.world_to_arm(p_world, yaw_world, v_world)
        msg = CartesianServoTarget()
        msg.header.frame_id = self.station.arm_frame
        msg.header.stamp = self.fresh_joint_stamp_msg()
        msg.tcp.position.x, msg.tcp.position.y, msg.tcp.position.z = map(float, arm_p)
        msg.tcp.orientation.x = math.cos(arm_yaw / 2)
        msg.tcp.orientation.y = math.sin(arm_yaw / 2)
        msg.tcp.orientation.w = 0.0
        msg.velocity.linear.x, msg.velocity.linear.y, msg.velocity.linear.z = map(float, arm_v)
        msg.active = True
        msg.carrying = bool(carrying)
        self.servo_pub.publish(msg)
        self.servo_engaged = True

    def send_servo_stop(self):
        msg = CartesianServoTarget()
        msg.header.frame_id = self.station.arm_frame
        msg.header.stamp = self.fresh_joint_stamp_msg()
        msg.active = False
        self.servo_pub.publish(msg)
        self.servo_engaged = False

    async def stop_servo(self, guard=None):
        self.servo_target_fn = None
        if self.servo_engaged or (self.cartesian_state is not None and self.cartesian_state.servo_active):
            self.send_servo_stop()
            await self.wait_cartesian_settled(guard=guard)
            try:
                tcp_tf = self.buffer.lookup_transform('world', self.tcp_frame, Time())
                tcp_p = xyz(tcp_tf.transform.translation)
                tcp_yaw = yaw_of(tcp_tf.transform.rotation)
                self.reference = (tcp_p, tcp_yaw)
            except TransformException:
                self.reference = None

    def carrier_world_velocity(self, carrier):
        odom = self.odom
        if odom is None:
            return np.zeros(3), 0.0
        v_lin = float(odom.twist.twist.linear.x)
        w_z = float(odom.twist.twist.angular.z)
        vx, vy = rotate_xy(v_lin, 0.0, carrier.yaw)
        return np.array([vx, vy, 0.0]), w_z

    def point_velocity_on_carrier(self, carrier, point_world):
        v_c, w_z = self.carrier_world_velocity(carrier)
        rel = np.asarray(point_world, dtype=float) - carrier.p
        return v_c + np.array([-w_z * rel[1], w_z * rel[0], 0.0])

    def horizontal_reach(self, p_world):
        return math.hypot(float(p_world[0]) - self.station.mount[0],
                          float(p_world[1]) - self.station.mount[1])

    def current_tcp_world(self):
        try:
            tf = self.buffer.lookup_transform('world', self.tcp_frame, Time()).transform
            return xyz(tf.translation), yaw_of(tf.rotation)
        except TransformException:
            return None

    def bay_cartridge(self):
        carrier = self.feedback.get('carrier')
        if carrier is None:
            return None, None, None, None
        bay = measured_carrier_seat(carrier, 'bay')
        for model in CARTRIDGE_MODELS:
            body = self.feedback.get(model)
            if body is not None and on_seat(body, bay):
                return carrier, bay, model, body
        return carrier, bay, None, None

    def set_collab(self, phase, rec_lin=0.0, rec_ang=0.0, clear=None):
        self.collab_phase = phase
        self.rec_lin_vel = float(rec_lin)
        self.rec_ang_vel = float(rec_ang)
        if clear is not None:
            self.clear_to_depart = bool(clear)
        self.publish_collab_status()

    def publish_collab_status(self):
        msg = CollabArmStatus()
        msg.header.frame_id = self.station.arm_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.station = self.station.name
        msg.phase = 'FAULT' if self.fault else self.collab_phase
        state = self.cartesian_state
        msg.tracking_active = bool(state.servo_active) if state is not None else False
        msg.tracking_error_mm = float(state.tracking_error_mm) if state is not None else 0.0
        msg.manipulability = float(state.manipulability) if state is not None else 0.0
        carrier = self.feedback.get('carrier')
        in_reach = False
        if carrier is not None:
            bay = measured_carrier_seat(carrier, 'bay')
            r_bay = self.horizontal_reach(bay.target_xy)
            in_reach = 0.46 <= r_bay <= 0.785
        msg.in_reach = in_reach
        msg.clear_to_depart = bool(self.clear_to_depart)
        msg.recommended_linear_vel = float(self.rec_lin_vel)
        msg.recommended_angular_vel = float(self.rec_ang_vel)
        self.collab_pub.publish(msg)

    def collab_tick(self):
        if self.fault:
            if self.servo_engaged:
                self.send_servo_stop()
            self.publish_collab_status()
            return
        if self.servo_target_fn is not None:
            try:
                target = self.servo_target_fn()
                if target is not None:
                    p_w, yaw_w, v_w, carrying = target
                    self.publish_servo_world(p_w, yaw_w, v_w, carrying=carrying)
            except Exception:
                pass
        elif (self.exchange_mode == 'docking' and self.arm_prepared and not self.busy
              and self.arm_from_world is not None):
            fresh = (self.carrier_collab is not None
                     and time.monotonic() - self.carrier_collab_wall < 0.8)
            in_this_zone = (fresh and self.carrier_collab.in_zone
                            and self.carrier_collab.station == self.station.name)
            if in_this_zone:
                carrier, bay, _, body = self.bay_cartridge()
                if body is not None:
                    hx, hy, _ = body.handle
                    jaw = self.jaw_heading(bay) + axis_error(body.yaw, bay.yaw)
                    v_h = self.point_velocity_on_carrier(carrier, body.handle)
                    self.publish_servo_world((hx, hy, CARRY_HEIGHT), jaw, v_h, carrying=False)
                    self.collab_phase = 'ANTICIPATING'
                    if not self.anticipating_logged:
                        self.anticipating_logged = True
                        self.get_logger().info(
                            f'Real-time anticipatory Cartesian tracking engaged for approaching carrier')
                elif self.servo_engaged:
                    self.send_servo_stop()
            else:
                if self.servo_engaged:
                    self.send_servo_stop()
                if self.collab_phase == 'ANTICIPATING':
                    self.collab_phase = 'IDLE'
                self.anticipating_logged = False
        self.publish_collab_status()

    @property
    def odom(self):
        return latest_message(self, self.odom_samples, 0.45)

    def on_joints(self, message):
        self.joint_samples.append(message)
        self.wait.notify()

    def on_cartesian_state(self, message):
        self.cartesian_state = message
        self.wait.notify()

    def positions(self, names):
        joints = latest_message(self, self.joint_samples, 0.35)
        if joints is None:
            return None
        values = dict(zip(joints.name, joints.position))
        if any(name not in values or not math.isfinite(values[name]) for name in names):
            return None
        return np.array([values[name] for name in names]), stamp_ns(joints.header.stamp)

    def fresh_joint_stamp_msg(self):
        joints = latest_message(self, self.joint_samples, 0.35)
        if joints is not None:
            return joints.header.stamp
        return self.get_clock().now().to_msg()

    def accept(self, request):
        if self.busy or self.fault or request.cycle <= self.latest_cycle:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def cancel(self, _goal):
        return CancelResponse.ACCEPT

    def stage(self, text):
        self.get_logger().info(f'Cycle {self.latest_cycle} | {text}')
        if self.goal is not None:
            self.goal.publish_feedback(ExchangeCartridges.Feedback(stage=text))

    def guard(self):
        if self.goal is not None and self.goal.is_cancel_requested:
            raise RuntimeError('Exchange canceled')
        if self.carrier_released:
            return
        odom = self.odom
        if self.exchange_mode == 'flyby':
            if odom is None:
                raise RuntimeError('Stale carrier odometry during flyby exchange')
            carrier = self.feedback.get('carrier')
            if carrier is None:
                raise RuntimeError('Missing carrier pose during flyby exchange')
            dist = math.hypot(carrier.p[0] - self.station.mount[0],
                              carrier.p[1] - self.station.mount[1])
            if dist > 2.6:
                raise RuntimeError(f'Carrier left collaborative flyby corridor ({dist:.2f} m)')
            return
        if not odometry_stopped(odom):
            raise RuntimeError('Carrier motion or stale odometry during exchange')
        x, y, heading = self.dock_origin
        pose = odom.pose.pose
        if (math.hypot(pose.position.x - x, pose.position.y - y) > 0.012
                or abs(wrap(yaw_of(pose.orientation) - heading)) > 0.035):
            raise RuntimeError('Carrier left its stopped docking position')

    def arm_transform(self):
        try:
            return self.buffer.lookup_transform(self.station.arm_frame, 'world', Time())
        except TransformException:
            return None

    async def prepare_arm(self):
        """Open gripper and move to ready hover posture in background during startup."""
        if self.arm_prepared or self.preparing or self.fault:
            return
        self.preparing = True
        try:
            t0_sim, t0_wall = self.wait.now, time.monotonic()
            await self.wait.until(lambda: self.wait.now > 0, 'Sim clock for arm prep', sim=120, wall=180)
            await self.check_controllers('gripper_controller', 'gripper_force_controller', guard=None)
            self.arm_from_world = (await self.wait.until(
                self.arm_transform, 'Workstation arm TF', sim=30, wall=90)).transform
            await self.wait.until(
                lambda: self.move_client.service_is_ready() and self.cartesian_state is not None,
                'Cartesian controller ready', sim=30, wall=90)
            await self.wait_cartesian_settled(min_revision=0, guard=None)
            await self.fingers_to((self.open_pos, self.open_pos), 0.55 if self.industrial_gripper else 2.0,
                                  guard=None)
            await self.move(MoveCartesian.Request.READY, duration=3.5 if self.rapid_cycle else 10.0,
                            guard=None, check_carrier=False)
            self.arm_prepared = True
            self.get_logger().info(
                f'Arm pre-positioned in ready hover ({self.wait.now - t0_sim:.2f} sim s / '
                f'{time.monotonic() - t0_wall:.2f} real s)')
        except Exception as error:
            self.get_logger().warning(f'Background arm preparation deferred: {error}')
        finally:
            self.preparing = False
            self.wait.notify()

    async def service(self, client, message, label, guard=None):
        await self.wait.until(client.service_is_ready, label + ' service', guard=guard)
        future = client.call_async(message)
        try:
            return await self.wait.result(future, label, sim=8.0, wall=45.0, guard=guard)
        finally:
            if not future.done():
                client.remove_pending_request(future)

    async def wait_cartesian_settled(self, min_revision=0, guard=None, min_stamp=0):
        def ready():
            state = self.cartesian_state
            if state is None:
                return None
            if state.fault:
                raise RuntimeError('Cartesian controller entered fault state')
            if state.settled and state.revision >= min_revision and stamp_ns(state.stamp) >= min_stamp:
                return state
            return None

        state = await self.wait.until(ready, 'Cartesian settling', sim=32.0, wall=180.0, guard=guard)
        self.settled_stamp = stamp_ns(state.stamp)
        return state

    async def admit_move(self, request, guard):
        await self.wait.until(self.move_client.service_is_ready, 'MoveCartesian service',
                              sim=8.0, wall=45.0, guard=guard)
        for attempt in range(4):
            await self.wait_cartesian_settled(guard=guard)
            request.tcp.header.stamp = self.fresh_joint_stamp_msg()
            response = await self.service(self.move_client, request, 'MoveCartesian', guard=guard)
            if response.accepted:
                return response.revision
            if not response.retryable or attempt == 3:
                raise RuntimeError(response.message)
            self.stage(f'Cartesian admission retry ({attempt + 1}) | {response.message}')
        raise RuntimeError('Cartesian motion admission failed')

    async def move(self, mode, p=None, yaw=None, duration=2.0, carrying=False,
                   measured_start=False, guard=None, model=None, check_carrier=True):
        def motion_guard():
            if check_carrier:
                self.guard()
            if guard:
                guard()

        effective_guard = motion_guard if (check_carrier or guard is not None) else None
        request = MoveCartesian.Request(mode=mode, duration=float(duration), carrying=carrying,
                                        measured_start=measured_start)
        if p is not None:
            arm = self.arm_from_world
            axes = rotation(arm.rotation)
            arm_p = xyz(arm.translation) + axes @ p
            arm_yaw = wrap(yaw + yaw_of(arm.rotation))
            target = PoseStamped()
            target.header.frame_id = self.station.arm_frame
            target.pose.position.x, target.pose.position.y, target.pose.position.z = map(float, arm_p)
            target.pose.orientation.x = math.cos(arm_yaw / 2)
            target.pose.orientation.y = math.sin(arm_yaw / 2)
            target.pose.orientation.w = 0.0
            request.tcp = target
        revision = await self.admit_move(request, effective_guard)
        await self.wait_cartesian_settled(min_revision=revision, guard=effective_guard)
        if p is not None:
            self.reference = np.array(p, dtype=float), float(yaw)
        if model is not None:
            return await self.settled_pair(model, effective_guard)
        return None

    async def fingers_to(self, positions, duration, guard='default'):
        active_guard = self.guard if guard == 'default' else guard
        await self.wait.until(self.gripper.server_is_ready, 'Gripper action', guard=active_guard)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.fingers
        point = JointTrajectoryPoint(positions=[float(v) for v in positions])
        sec = int(duration)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = int(round((duration - sec) * 1e9))
        goal.trajectory.points = [point]
        handle = await self.wait.result(self.gripper.send_goal_async(goal), 'Gripper goal',
                                        guard=active_guard)
        if not handle.accepted:
            raise RuntimeError('Gripper goal rejected')
        self.active_gripper_goal = handle
        outcome = await self.wait.result(handle.get_result_async(), 'Gripper action result',
                                         sim=10.0, guard=active_guard)
        self.active_gripper_goal = None
        if (outcome.status != GoalStatus.STATUS_SUCCEEDED
                or outcome.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f'Gripper action failed: {outcome.result.error_string}')

    async def check_controllers(self, active, inactive, guard='default'):
        active_guard = self.guard if guard == 'default' else guard
        response = await self.service(self.controllers, ListControllers.Request(),
                                      'Controller state confirmation', active_guard)
        controllers = {controller.name: controller for controller in response.controller}
        for name, state, joints in (('effort_controller', 'active', self.arm_joints),
                                    (active, 'active', self.fingers),
                                    (inactive, 'inactive', ())):
            controller = controllers.get(name)
            actual = controller.state if controller else 'missing'
            if actual != state:
                raise RuntimeError(f'{name} is {actual}, expected {state}')
            if set(controller.claimed_interfaces) != {f'{joint}/effort' for joint in joints}:
                raise RuntimeError(f'{name} claimed unexpected effort interfaces: '
                                   f'{list(controller.claimed_interfaces)}')

    async def switch_force(self, enabled):
        active, inactive = (('gripper_force_controller', 'gripper_controller') if enabled
                            else ('gripper_controller', 'gripper_force_controller'))
        request = SwitchController.Request()
        request.activate_controllers = [active]
        request.deactivate_controllers = [inactive]
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = 5
        response = await self.service(self.switch_client, request, 'Switch finger controller', self.guard)
        if not response.ok:
            raise RuntimeError(f'Could not switch finger joints from {inactive} to {active}')
        self.force_active = enabled
        if enabled:
            await self.wait.until(lambda: self.force.get_subscription_count() > 0,
                                  'Finger effort subscriber', guard=self.guard)

    async def grip(self):
        close_time = 0.55 if self.industrial_gripper else 2.0
        await self.fingers_to((0.008, 0.008), close_time)
        await self.switch_force(True)
        stable = Stable(0.06 if self.rapid_cycle else 0.20)
        started = self.get_clock().now().nanoseconds

        def engaged():
            self.force.publish(Float64MultiArray(data=list(GRASP_EFFORT)))
            sample = self.positions(self.fingers)
            return sample and sample[1] > started and stable.update(
                sample[0], sample[1], lambda a, b: np.max(abs(a - b)) < 0.001)

        await self.wait.until(engaged, 'Finger force settling', sim=5.0, guard=self.guard)

    async def open_grip(self, support):
        self.releasing = True
        started = self.wait.now
        stable = Stable(0.04 if self.rapid_cycle else 0.15)
        target_open = self.open_pos

        def opened():
            sample = self.positions(self.fingers)
            if sample is None:
                return False
            q, stamp = sample
            limit = min(6.0, 2.0 + 3.0 * (self.wait.now - started))
            forces = -np.clip(1.2 + 600.0 * (q - target_open), 0.0, limit)
            self.force.publish(Float64MultiArray(data=forces.tolist()))
            ok = q if np.max(abs(q - target_open)) < 0.002 else None
            return stable.update(ok, stamp, lambda a, b: np.max(abs(a - b)) < 0.0015)

        await self.wait.until(opened, 'Open fingers under effort', sim=5.0, guard=support)
        await self.switch_force(False)
        self.releasing = False
        await self.fingers_to((target_open, target_open), 0.15 if self.industrial_gripper else 1.0)

    def paired(self, model):
        result = self.feedback.pair(model, self.buffer, self.tcp_frame, max_age=0.50)
        if result is None:
            raise RuntimeError(f'Missing synchronized cartridge/TCP feedback for {model}')
        return result

    async def settled_pair(self, model, guard, frame=None):
        return await self.wait.until(
            lambda: self.feedback.pair(model, self.buffer, frame or self.tcp_frame,
                                       min_stamp=self.settled_stamp, max_age=0.45),
            f'{model}: synchronized pose after Cartesian settling', sim=2.5, wall=20.0, guard=guard)

    async def set_payload(self, model, state, guard):
        def payload_guard():
            self.guard()
            if guard:
                guard()

        for attempt in range(3):
            settled = await self.wait_cartesian_settled(guard=payload_guard)
            prev_rev = settled.revision
            body, tip = await self.settled_pair(model, payload_guard, self.payload_frame)
            mass = 0.0 if state == 'empty' else self.cartridge_mass
            request = SetPayload.Request(state=state, mass=mass)
            request.center.header.frame_id = self.payload_frame
            request.center.header.stamp = self.fresh_joint_stamp_msg()
            if mass:
                center = tip.r.T @ (body.p + body.r @ self.cartridge_com - tip.p)
                request.center.point.x, request.center.point.y, request.center.point.z = map(float, center)
            response = await self.service(self.payload_client, request, 'Set payload', payload_guard)
            if response.success:
                await self.wait_cartesian_settled(min_revision=prev_rev + 1, guard=payload_guard)
                return
            if attempt == 2:
                raise RuntimeError(response.message)
            self.stage(f'Set payload retry ({attempt + 1}) | {response.message}')

    def current_seats(self):
        carrier = self.feedback.get('carrier')
        if carrier is None:
            raise RuntimeError('Missing measured carrier pose')
        seats = {'bay': measured_carrier_seat(carrier, 'bay')}
        seats.update(self.station.seats)
        return seats

    def physical_seat(self, name):
        if name in self.station.seats:
            return self.station.seats[name]
        carrier = self.feedback.get('carrier')
        if carrier is None:
            raise RuntimeError('Missing measured carrier pose')
        return measured_carrier_seat(carrier, name)

    async def capture(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.stage('Overhead vision ON')
        self.overhead.set_active(True)
        started = self.get_clock().now().nanoseconds
        image = info = None
        used = 0
        failure = 'waiting for image and CameraInfo'

        def on_image(msg):
            nonlocal image
            image = msg
            self.wait.notify()

        def on_info(msg):
            nonlocal info
            info = msg
            self.wait.notify()

        def read():
            nonlocal used, failure
            if info is None or image is None or (image.width, image.height) != (info.width, info.height):
                return None
            stamp = stamp_ns(image.header.stamp)
            if stamp <= max(used, started) or not self.feedback.fresh(stamp, 0.70):
                return None
            used = stamp
            pixels = None

            def preview(status, seats_view=None, seen_view=None, accepted=False):
                if pixels is not None and (accepted or self.overhead.wants_frame(image.header)):
                    frame = (draw_snapshot(pixels, projection, seats_view, seen_view)
                             if seats_view is not None else pixels)
                    self.overhead.show(frame, image.header, status, accepted)

            try:
                pixels = self.bridge.imgmsg_to_cv2(image, 'bgr8')
                if (image.header.frame_id != self.station.optical_frame
                        or info.header.frame_id != image.header.frame_id):
                    raise ValueError('Overhead frames do not match the optical TF')
                transform = self.buffer.lookup_transform('world', self.station.optical_frame,
                                                         Time.from_msg(image.header.stamp)).transform
                projection = Projection(info.k, info.d, xyz(transform.translation),
                                        rotation(transform.rotation))
                if self.exchange_mode == 'flyby':
                    carrier_at_img = self.feedback.nearest('carrier', stamp, max_diff=0.25) or self.feedback.get('carrier')
                    if carrier_at_img is None:
                        raise ValueError('Waiting for carrier pose near image stamp')
                    seats = {'bay': measured_carrier_seat(carrier_at_img, 'bay'), **self.station.seats}
                    bodies = {name: (self.feedback.nearest(name, stamp, max_diff=0.25) or self.feedback.get(name))
                              for name in CARTRIDGE_MODELS}
                else:
                    seats = self.current_seats()
                    bodies = {name: self.feedback.get(name) for name in CARTRIDGE_MODELS}
                if any(body is None for body in bodies.values()):
                    raise ValueError('Waiting for fresh cartridge poses')
                seats, seen, models = classify_snapshot(pixels, projection, seats, bodies)
                occupied = {key: view.state if view else 'empty' for key, view in seen.items()}
                pairs = self.exchange_pairs(occupied)
            except (TransformException, ValueError, RuntimeError, cv2.error, CvBridgeError) as error:
                failure = str(error)
                preview(failure)
                return None
            preview('Snapshot accepted', seats, seen, accepted=True)
            return seats, seen, models, pairs

        subscriptions = [
            self.create_subscription(Image, 'overhead/image_raw', on_image, qos),
            self.create_subscription(CameraInfo, 'overhead/camera_info', on_info, qos),
        ]
        try:
            snapshot = await self.wait.until(read, 'Overhead snapshot', sim=8.0, wall=45.0,
                                             guard=self.guard)
            seats, seen, _, _ = snapshot
            targets = ', '.join(f'{name}={seen[name].state if seen[name] else "empty"}'
                                for name in seats)
            self.stage(f'Overhead snapshot accepted {image.width}x{image.height} | {targets}')
            return snapshot
        except RuntimeError as error:
            raise RuntimeError(f'{error}. Last camera diagnostic: {failure}') from error
        finally:
            for subscription in subscriptions:
                self.destroy_subscription(subscription)
            self.overhead.set_active(False)
            self.stage('Overhead vision OFF')

    def exchange_pairs(self, occupied):
        if self.station.name == 'machine':
            if occupied.get('bay') != CHARGED or occupied.get('machine') != SPENT or occupied.get('buffer') != 'empty':
                raise RuntimeError(
                    f'Machine expects bay=charged, machine=spent, buffer=empty; saw {occupied}')
            return [('bay', 'buffer'), ('machine', 'bay'), ('buffer', 'machine')]
        slots = self.station.seats
        ready = [key for key in slots if occupied.get(key) == CHARGED]
        free = [key for key in slots if occupied.get(key) == 'empty']
        if occupied.get('bay') != SPENT or len(ready) != 1 or len(free) != 1:
            raise RuntimeError(
                f'Charger expects bay=spent, one charged slot, one free slot; saw {occupied}')
        return [('bay', free[0]), (ready[0], 'bay')]

    @staticmethod
    def jaw_heading(seat):
        return seat.yaw

    async def over_seat(self, seat, label='Empty travel'):
        tx, ty = seat.target_xy
        self.stage(label)
        await self.move(MoveCartesian.Request.ARC, (tx, ty, CARRY_HEIGHT),
                        self.jaw_heading(seat), duration=1.8 if self.rapid_cycle else 6.0)

    async def flyby_pick_and_lift(self, model, state, src):
        """Intercept, descend, grasp, and lift a cartridge on the fly while the carrier curves through reach."""
        t_stage = self.wait.now
        self.set_collab('APPROACH_CURVE', rec_lin=0.26)
        PRE_PICK_Z = 0.96
        phase = {
            'mode': 'intercept',
            't0': self.wait.now,
            'z0': CARRY_HEIGHT,
            'freeze_xy': None,
            'freeze_yaw': None,
        }
        mx, my = self.station.mount[0], self.station.mount[1]

        def clamp_xy(px, py, max_r):
            dx, dy = px - mx, py - my
            r = math.hypot(dx, dy)
            if r > max_r and r > 1e-6:
                return mx + dx * (max_r / r), my + dy * (max_r / r)
            return px, py

        def target_fn():
            carrier = self.feedback.get('carrier')
            body = self.feedback.get(model)
            if carrier is None or body is None:
                return None
            bay = measured_carrier_seat(carrier, 'bay')
            hx, hy, hz = body.handle
            jaw = self.jaw_heading(bay) + axis_error(body.yaw, bay.yaw)
            v_h = self.point_velocity_on_carrier(carrier, body.handle)
            now = self.wait.now
            mode = phase['mode']
            if mode == 'intercept':
                # Stay at CARRY_HEIGHT until TCP swings over to the carrier sector, then drop to PRE_PICK_Z.
                tcp = self.current_tcp_world()
                tx, ty = clamp_xy(hx, hy, 0.77)
                z_cmd = CARRY_HEIGHT
                if tcp is not None and math.hypot(tcp[0][0] - tx, tcp[0][1] - ty) < 0.22:
                    z_cmd = PRE_PICK_Z
                return (hx, hy, z_cmd), jaw, (v_h[0], v_h[1], 0.0), False
            if mode == 'descend':
                dur = 0.50
                u = min(1.0, max(0.0, (now - phase['t0']) / dur))
                s = u * u * (3.0 - 2.0 * u)
                z_cmd = phase['z0'] + s * (hz - phase['z0'])
                vz = (hz - phase['z0']) * 6.0 * u * (1.0 - u) / dur if u < 1.0 else 0.0
                return (hx, hy, z_cmd), jaw, (v_h[0], v_h[1], vz), True
            if mode == 'grasp':
                return (hx, hy, hz), jaw, (v_h[0], v_h[1], 0.0), True
            if mode == 'lift':
                dur = 0.65
                u = min(1.0, max(0.0, (now - phase['t0']) / dur))
                s = u * u * (3.0 - 2.0 * u)
                z_cmd = phase['z0'] + s * (CARRY_HEIGHT - phase['z0'])
                vz = (CARRY_HEIGHT - phase['z0']) * 6.0 * u * (1.0 - u) / dur if u < 1.0 else 0.0
                if z_cmd < phase['z0'] + 0.085 and phase['freeze_xy'] is None:
                    return (hx, hy, z_cmd), jaw, (v_h[0], v_h[1], vz), True
                if phase['freeze_xy'] is None:
                    phase['freeze_xy'] = clamp_xy(hx, hy, 0.725)
                    phase['freeze_yaw'] = jaw
                fx, fy = phase['freeze_xy']
                return (fx, fy, z_cmd), phase['freeze_yaw'], (0.0, 0.0, vz), True
            return None

        self.servo_target_fn = target_fn
        try:
            # 1. Intercept the approaching moving handle in real-time servo mode.
            t_mark = self.wait.now

            def ready_for_descent():
                carrier = self.feedback.get('carrier')
                body = self.feedback.get(model)
                tcp = self.current_tcp_world()
                if carrier is None or body is None or tcp is None:
                    return False
                hx, hy, _ = body.handle
                r = self.horizontal_reach((hx, hy))
                if r <= 0.785:
                    if self.collab_phase != 'TRACKING_PICK':
                        self.set_collab('TRACKING_PICK', rec_lin=0.055)
                elif r <= 0.90:
                    self.set_collab('APPROACH_CURVE', rec_lin=0.11)
                else:
                    self.set_collab('APPROACH_CURVE', rec_lin=0.26)
                xy_err = math.hypot(tcp[0][0] - hx, tcp[0][1] - hy)
                return r <= 0.770 and xy_err <= 0.040 and tcp[0][2] <= PRE_PICK_Z + 0.055

            await self.wait.until(ready_for_descent, f'Flyby intercept {model}',
                                  sim=22.0, wall=140.0, guard=self.guard)
            dt_approach = self.wait.now - t_mark

            # 2. Smooth synchronized descent onto the moving handle.
            t_mark = self.wait.now
            tcp_now = self.current_tcp_world()
            phase['z0'] = float(tcp_now[0][2]) if tcp_now is not None else PRE_PICK_Z
            phase['t0'] = self.wait.now
            phase['mode'] = 'descend'
            self.set_collab('TRACKING_PICK', rec_lin=0.055)
            odom_start = self.odom
            v_start = float(odom_start.twist.twist.linear.x) if odom_start else 0.0
            st = self.cartesian_state
            self.stage(
                f'Flyby descent ON-THE-FLY | carrier_v={v_start:.3f}m/s '
                f'err={st.tracking_error_mm if st else 0.0:.1f}mm '
                f'manip={st.manipulability if st else 0.0:.3f}')

            def descent_aligned():
                if self.wait.now - phase['t0'] < 0.50:
                    return False
                body = self.feedback.get(model)
                tcp = self.current_tcp_world()
                if body is None or tcp is None:
                    return False
                err = float(np.linalg.norm(body.handle - tcp[0]))
                if err <= 0.016 or (self.wait.now - phase['t0'] >= 0.85 and err <= 0.024):
                    return True
                return False

            await self.wait.until(descent_aligned, f'Flyby descent {model}', sim=3.0, guard=self.guard)
            dt_down = self.wait.now - t_mark

            # 3. Close industrial gripper while 100 Hz servo continues matching carrier velocity.
            t_mark = self.wait.now
            phase['mode'] = 'grasp'
            c_before = self.feedback.get('carrier')
            await self.grip()
            c_after = self.feedback.get('carrier')
            disp_mm = (float(np.linalg.norm(c_after.p[:2] - c_before.p[:2])) * 1000.0
                       if c_before is not None and c_after is not None else 0.0)
            odom_grasp = self.odom
            v_grasp = float(odom_grasp.twist.twist.linear.x) if odom_grasp else 0.0
            dt_grip = self.wait.now - t_mark
            self.stage(
                f'Flyby GRASPED on the fly! carrier_v={v_grasp:.3f}m/s '
                f'travel_during_grasp={disp_mm:.1f}mm')

            # 4. Breakaway synchronized lift to CARRY_HEIGHT.
            t_mark = self.wait.now
            tcp_lift = self.current_tcp_world()
            phase['z0'] = float(tcp_lift[0][2]) if tcp_lift is not None else (BAY_FLOOR + HANDLE_OFFSET[2])
            phase['t0'] = self.wait.now
            phase['freeze_xy'] = None
            phase['mode'] = 'lift'

            def lifted():
                if self.wait.now - phase['t0'] < 0.65:
                    return False
                tcp = self.current_tcp_world()
                return tcp is not None and tcp[0][2] >= CARRY_HEIGHT - 0.025

            await self.wait.until(lifted, f'Flyby lift {model}', sim=3.5, guard=self.guard)
            await self.stop_servo(guard=self.guard)
            self.set_collab('SWAPPING', rec_lin=0.018)
            measured, tcp = await self.settled_pair(model, self.guard)
            source = self.physical_seat(src)
            _, low, _ = footprint(measured, source)
            if low < 0.015 or np.linalg.norm(measured.handle - tcp.p) > 0.036:
                raise RuntimeError(f'Flyby lift verification failed for {model}: low={low*1000:.1f} mm')
            dt_lift = self.wait.now - t_mark
            return measured, tcp, dt_approach, dt_down, dt_grip, dt_lift
        finally:
            self.servo_target_fn = None

    async def flyby_deposit(self, model, holding):
        """Deposit replacement cartridge onto the moving carrier deck while curving out."""
        measured, tcp = holding()
        diff_local = rotate_xy(*(measured.p - tcp.p)[:2], -tcp.yaw)
        yaw_off = axis_error(measured.yaw, tcp.yaw)
        target_z = BAY_FLOOR + HANDLE_OFFSET[2] + 0.001
        mx, my = self.station.mount[0], self.station.mount[1]
        phase = {
            'mode': 'descend',
            't0': self.wait.now,
            'z0': float(tcp.p[2]),
            'freeze_xy': None,
            'freeze_yaw': None,
        }

        def clamp_xy(px, py, max_r):
            dx, dy = px - mx, py - my
            r = math.hypot(dx, dy)
            if r > max_r and r > 1e-6:
                return mx + dx * (max_r / r), my + dy * (max_r / r)
            return px, py

        def target_fn():
            carrier = self.feedback.get('carrier')
            if carrier is None:
                return None
            bay = measured_carrier_seat(carrier, 'bay')
            tx, ty = bay.target_xy
            jaw_goal = self.jaw_heading(bay) - yaw_off
            ox, oy = rotate_xy(diff_local[0], diff_local[1], jaw_goal)
            px, py = tx - ox, ty - oy
            v_deck = self.point_velocity_on_carrier(carrier, (tx, ty, target_z))
            now = self.wait.now
            mode = phase['mode']
            if mode == 'descend':
                dur = 0.80
                u = min(1.0, max(0.0, (now - phase['t0']) / dur))
                s = u * u * (3.0 - 2.0 * u)
                z_cmd = phase['z0'] + s * (target_z - phase['z0'])
                vz = (target_z - phase['z0']) * 6.0 * u * (1.0 - u) / dur if u < 1.0 else 0.0
                return (px, py, z_cmd), jaw_goal, (v_deck[0], v_deck[1], vz), True
            if mode == 'release':
                return (px, py, target_z), jaw_goal, (v_deck[0], v_deck[1], 0.0), True
            if mode == 'retract':
                dur = 0.55
                u = min(1.0, max(0.0, (now - phase['t0']) / dur))
                s = u * u * (3.0 - 2.0 * u)
                z_cmd = phase['z0'] + s * (CARRY_HEIGHT - phase['z0'])
                vz = (CARRY_HEIGHT - phase['z0']) * 6.0 * u * (1.0 - u) / dur if u < 1.0 else 0.0
                if z_cmd < phase['z0'] + 0.090 and phase['freeze_xy'] is None:
                    return (px, py, z_cmd), jaw_goal, (v_deck[0], v_deck[1], vz), False
                if phase['freeze_xy'] is None:
                    phase['freeze_xy'] = clamp_xy(px, py, 0.725)
                    phase['freeze_yaw'] = jaw_goal
                fx, fy = phase['freeze_xy']
                return (fx, fy, z_cmd), phase['freeze_yaw'], (0.0, 0.0, vz), False
            return None

        self.servo_target_fn = target_fn
        try:
            # Start carrier retreating smoothly along exit curve while arm descends on the fly.
            self.set_collab('TRACKING_DEPOSIT', rec_lin=-0.050)
            c_before = self.feedback.get('carrier')

            def descended():
                if self.wait.now - phase['t0'] < 0.86:
                    return False
                body = self.feedback.get(model)
                if body is None:
                    return False
                _, _, high = footprint(body, self.physical_seat('bay'))
                return high <= 0.012 or (self.wait.now - phase['t0'] >= 1.15)

            await self.wait.until(descended, f'Flyby deposit descent {model}', sim=3.5, guard=self.guard)

            def support():
                self.guard()
                body = self.feedback.get(model)
                if body is None:
                    raise RuntimeError('Lost cartridge feedback during flyby release')
                return body

            phase['mode'] = 'release'
            await self.open_grip(support)
            c_after = self.feedback.get('carrier')
            disp_mm = (float(np.linalg.norm(c_after.p[:2] - c_before.p[:2])) * 1000.0
                       if c_before is not None and c_after is not None else 0.0)
            odom_dep = self.odom
            v_dep = float(odom_dep.twist.twist.linear.x) if odom_dep else 0.0
            self.stage(
                f'Flyby DEPOSITED on the fly! carrier_v={v_dep:.3f}m/s '
                f'travel_during_deposit={disp_mm:.1f}mm')

            # Retract straight clear of handle while continuing to match carrier velocity on breakaway.
            tcp_now = self.current_tcp_world()
            phase['z0'] = float(tcp_now[0][2]) if tcp_now is not None else target_z
            phase['t0'] = self.wait.now
            phase['freeze_xy'] = None
            phase['mode'] = 'retract'

            def retracted():
                if self.wait.now - phase['t0'] < 0.55:
                    return False
                tcp = self.current_tcp_world()
                return tcp is not None and tcp[0][2] >= 1.04

            await self.wait.until(retracted, f'Flyby deposit retract {model}', sim=3.5, guard=self.guard)
            await self.stop_servo(guard=self.guard)
            await self.set_payload(model, 'empty', support)

            # Confirm battery sits flat on the moving carrier deck (2 consecutive fresh frames).
            ok_frames = [0]
            last_stamp = [0]

            def on_moving_deck():
                body = support()
                if body.stamp == last_stamp[0]:
                    return False
                last_stamp[0] = body.stamp
                seat = self.physical_seat('bay')
                _, _, high = footprint(body, seat)
                if on_seat(body, seat) and high <= 0.015:
                    ok_frames[0] += 1
                else:
                    ok_frames[0] = 0
                return ok_frames[0] >= 2

            await self.wait.until(on_moving_deck, 'Flyby deck support check', sim=3.0, guard=self.guard)
            # Release carrier immediately so it curves away in parallel with final arm wrap-up!
            self.carrier_released = True
            self.set_collab('CLEAR_DEPART', rec_lin=-0.32, clear=True)
            self.stage('CLEAR_TO_DEPART signaled — carrier curving away in parallel!')
        finally:
            self.servo_target_fn = None

    async def pick_place(self, model, state, src, dst, seats):
        t0_sim, t0_wall = self.wait.now, time.monotonic()
        source = self.physical_seat(src)
        dest = self.physical_seat(dst)
        self.stage(f'Transfer {src}->{dst} ({state} {model})')

        if self.exchange_mode == 'flyby' and src == 'bay':
            measured, tcp, dt_approach, dt_down, dt_grip, dt_lift = await self.flyby_pick_and_lift(
                model, state, src)
            grasp = tcp.r.T @ (measured.handle - tcp.p)
        else:
            # Measure exact fresh pose directly before approaching so we need one single descent.
            measured = await self.wait.until(lambda: self.feedback.get(model),
                                             f'{model} pose before pick', sim=2.0, guard=self.guard)
            if not on_seat(measured, source):
                raise RuntimeError(f'{model} no longer on {src}')
            hx, hy, hz = measured.handle
            jaw = self.jaw_heading(source) + axis_error(measured.yaw, source.yaw)

            # 1. Empty arc above the handle at CARRY_HEIGHT.
            t_mark = self.wait.now
            above = np.array([hx, hy, CARRY_HEIGHT], dtype=float)
            if (self.reference is None or np.linalg.norm(self.reference[0] - above) > 0.025
                    or abs(wrap(self.reference[1] - jaw)) > 0.05):
                await self.move(MoveCartesian.Request.ARC, above, jaw,
                                duration=1.8 if self.rapid_cycle else 6.0)
            dt_approach = self.wait.now - t_mark

            # 2. Single fast linear descent straight to measured handle (carrying=True engages contact stiffness).
            t_mark = self.wait.now
            measured, tcp = await self.move(MoveCartesian.Request.LINEAR, (hx, hy, hz), jaw,
                                            duration=1.1 if self.rapid_cycle else 3.2,
                                            carrying=True, model=model)
            err = np.linalg.norm(measured.handle - tcp.p)
            yaw_err = abs(axis_error(measured.yaw, tcp.yaw))
            if err > 0.012 or yaw_err > 0.06:
                # One fast alignment trim only if static bias exceeded 12 mm.
                ref, _ = self.reference
                delta = measured.handle - tcp.p
                measured, tcp = await self.move(MoveCartesian.Request.LINEAR, ref + delta,
                                                jaw + axis_error(measured.yaw, tcp.yaw),
                                                duration=0.45 if self.rapid_cycle else 1.2,
                                                carrying=True, model=model)
                if np.linalg.norm(measured.handle - tcp.p) > 0.014:
                    raise RuntimeError(f'TCP alignment error {np.linalg.norm(measured.handle - tcp.p)*1000:.1f} mm')
            dt_down = self.wait.now - t_mark

            # 3. Fast grasp.
            t_mark = self.wait.now
            await self.grip()
            dt_grip = self.wait.now - t_mark

            # 4. Single continuous vertical lift directly to CARRY_HEIGHT.
            t_mark = self.wait.now
            p, jaw = self.reference
            lift_target = np.array([p[0], p[1], CARRY_HEIGHT], dtype=float)
            measured, tcp = await self.move(MoveCartesian.Request.LINEAR, lift_target, jaw,
                                            duration=1.1 if self.rapid_cycle else 3.2,
                                            carrying=True, model=model)
            _, low, _ = footprint(measured, source)
            if low < 0.015 or np.linalg.norm(measured.handle - tcp.p) > 0.032:
                raise RuntimeError(f'Lift verification failed for {model}: low={low*1000:.1f} mm')
            grasp = tcp.r.T @ (measured.handle - tcp.p)
            dt_lift = self.wait.now - t_mark

        def holding():
            cartridge, tool = self.paired(model)
            if not self.rapid_cycle:
                grip_vec = tool.r.T @ (cartridge.handle - tool.p)
                drift = float(np.linalg.norm(grip_vec - grasp))
                if drift > 0.020 or cartridge.r[2, 2] < 0.985:
                    raise RuntimeError(f'{model}: grasp drift {drift*1000:.1f} mm')
            return cartridge, tool

        def lowest_corner(cartridge):
            return float(min(CORNERS @ cartridge.r[2] + cartridge.p[2]))

        # 5. Fast gravity payload update.
        t_mark = self.wait.now
        await self.set_payload(model, 'spent' if state == SPENT else 'new', holding)
        measured, tcp = holding()
        low_world = lowest_corner(measured)
        ref, jaw = self.reference
        if low_world < TRAVEL_CLEARANCE + TRAVEL_RESERVE:
            z = min(MAX_CARRY_HEIGHT, ref[2] + (TRAVEL_CLEARANCE + TRAVEL_RESERVE) - low_world + 0.005)
            if z > ref[2] + 0.002:
                measured, tcp = await self.move(MoveCartesian.Request.LINEAR, (ref[0], ref[1], z), jaw,
                                                duration=0.45, carrying=True, guard=holding, model=model)
        dt_payload = self.wait.now - t_mark

        def travel_guard():
            cartridge, _ = holding()
            if lowest_corner(cartridge) < TRAVEL_CLEARANCE:
                raise RuntimeError(
                    f'{model}: lowest corner {lowest_corner(cartridge)*1000:.1f} mm during travel')

        # 6. Smooth loaded arc to destination target point (refresh dynamic bay seat in flyby mode).
        t_mark = self.wait.now
        dest = self.physical_seat(dst)
        tx, ty = dest.target_xy
        jaw_at_dest = self.jaw_heading(dest) - axis_error(measured.yaw, tcp.yaw)
        difference = measured.p - tcp.p
        ox, oy = rotate_xy(*difference[:2], wrap(jaw_at_dest - tcp.yaw))
        ref, _ = self.reference
        ax, ay = tx - ox, ty - oy
        if self.exchange_mode == 'flyby' and dst == 'bay':
            mx, my = self.station.mount[0], self.station.mount[1]
            r_arc = math.hypot(ax - mx, ay - my)
            if r_arc > 0.735:
                ax = mx + (ax - mx) * (0.735 / r_arc)
                ay = my + (ay - my) * (0.735 / r_arc)
        arc_target = (ax, ay, ref[2])
        await self.move(MoveCartesian.Request.ARC, arc_target, jaw_at_dest,
                        duration=2.2 if self.rapid_cycle else 8.0,
                        carrying=True, guard=travel_guard, model=model)
        dt_arc = self.wait.now - t_mark

        # 7. Deposit (on-the-fly tracking onto moving bay in flyby mode; direct flat deposit otherwise).
        t_mark = self.wait.now
        if self.exchange_mode == 'flyby' and dst == 'bay':
            await self.flyby_deposit(model, holding)
        else:
            await self.deposit(model, dst, dest, holding)
        dt_deposit = self.wait.now - t_mark

        total_sim = self.wait.now - t0_sim
        total_wall = time.monotonic() - t0_wall
        self.stage(
            f'Done {src}->{dst} in {total_sim:.2f} sim s ({total_wall:.2f} real s) | '
            f'appr={dt_approach:.2f} down={dt_down:.2f} grip={dt_grip:.2f} lift={dt_lift:.2f} '
            f'pay={dt_payload:.2f} arc={dt_arc:.2f} dep={dt_deposit:.2f}')

    async def deposit(self, model, name, dest, holding):
        # Only trim XY on walled sockets if the measured margin is actually tight.
        if not dest.open_surface:
            body, _ = holding()
            margin, low, _ = footprint(body, dest)
            if margin < 0.008:
                tx, ty = dest.target_xy
                error = np.array([tx, ty]) - body.p[:2]
                yaw_step = -axis_error(body.yaw, dest.yaw)
                ref, yaw = self.reference
                shift = error * min(1.0, 0.025 / max(1e-6, np.linalg.norm(error)))
                await self.move(MoveCartesian.Request.LINEAR, ref + np.append(shift, 0.0),
                                yaw + np.clip(yaw_step, -0.06, 0.06),
                                duration=0.55, carrying=True, guard=holding, model=model)

        def descent_guard():
            body, _ = holding()
            margin, low, high = footprint(body, self.physical_seat(name))
            if not dest.open_surface and not self.rapid_cycle and (margin < 0.001 or low < -0.003):
                raise RuntimeError(f'{name}: unsafe descent margin={margin:.4f} m low={low:.4f} m')
            return low, high

        # Descend directly to the calibrated flat-seat unload height (dest.z + handle + 1 mm)
        # so all four corners settle on the bed and hooks drop ~6 mm clear below the handle.
        target_z = dest.z + HANDLE_OFFSET[2] + 0.001
        ref, yaw = self.reference
        if ref[2] - target_z > 0.002:
            await self.move(MoveCartesian.Request.DESCEND, (ref[0], ref[1], target_z), yaw,
                            duration=1.1 if self.rapid_cycle else 3.0,
                            carrying=True, guard=descent_guard, model=model)
        low, high = descent_guard()
        if high > 0.008:
            ref, yaw = self.reference
            extra = min(0.015, high - 0.002)
            await self.move(MoveCartesian.Request.DESCEND, ref - [0.0, 0.0, extra], yaw,
                            duration=0.35, carrying=True, guard=descent_guard, model=model)

        def support():
            self.guard()
            body = self.feedback.get(model)
            if body is None:
                raise RuntimeError('Lost cartridge feedback during release')
            return body

        await self.open_grip(support)
        await self.set_payload(model, 'empty', support)

        # Quick handle-to-hook clearance check (passes on first try with -0.026 m industrial opening).
        for attempt in range(3):
            body, tool = self.paired(model)
            bounds = (HANDLE_BOX @ body.r.T + body.p - tool.p) @ tool.r
            sample = self.positions(self.fingers)
            if sample is None or np.max(abs(sample[0] - self.open_pos)) > 0.003:
                raise RuntimeError('Fingers not open at disengagement')
            q = sample[0]
            lower = float(bounds[:, 1].max()) - (0.020 - q[1]) + 0.002
            upper = float(bounds[:, 1].min()) - (-0.020 + q[0]) - 0.002
            if lower <= 0.0 <= upper:
                break
            self.get_logger().warning(
                f'Disengage check attempt={attempt} on {name}: lower={lower*1000:.1f}mm '
                f'upper={upper*1000:.1f}mm q=[{q[0]*1000:.1f},{q[1]*1000:.1f}]mm '
                f'bounds_y=[{bounds[:,1].min()*1000:.1f},{bounds[:,1].max()*1000:.1f}]mm '
                f'body=({body.p[0]:.3f},{body.p[1]:.3f},{body.p[2]:.3f},yaw={math.degrees(body.yaw):.1f}deg) '
                f'tool=({tool.p[0]:.3f},{tool.p[1]:.3f},{tool.p[2]:.3f},yaw={math.degrees(tool.yaw):.1f}deg)')
            if lower > upper or attempt == 2:
                raise RuntimeError('Handle-to-hook clearance could not be verified')
            shift = tool.r @ [0.0, np.clip(np.clip(0.0, lower, upper), -0.012, 0.012), 0.0]
            shift[2] = 0.0
            await self.move(MoveCartesian.Request.LINEAR, tool.p + shift, tool.yaw,
                            duration=0.45, measured_start=True, guard=support, model=model)

        # Fast straight vertical retreat to CARRY_HEIGHT.
        _, tool = self.paired(model)
        retreat = tool.p.copy()
        retreat[2] = max(CARRY_HEIGHT, tool.p[2] + 0.080)
        await self.move(MoveCartesian.Request.LINEAR, retreat, tool.yaw,
                        duration=0.95 if self.rapid_cycle else 3.0,
                        measured_start=True, guard=support, model=model)

        # Confirm cartridge rests stably on the target seat/flat surface before proceeding.
        stable = Stable(0.05 if self.rapid_cycle else 0.25)

        def supported():
            body = support()
            seat = self.physical_seat(name)
            corners = CORNERS @ body.r.T + body.p
            return stable.update(corners if on_seat(body, seat) else None,
                                 body.stamp, lambda a, b: np.linalg.norm(a - b, axis=1).max() < 0.003)

        await self.wait.until(supported, f'Cartridge support on {name}', sim=3.5, guard=self.guard)

    async def execute(self, goal):
        self.goal = goal
        self.latest_cycle = goal.request.cycle
        self.carrier_released = False
        self.clear_to_depart = False
        t0_sim, t0_wall = self.wait.now, time.monotonic()
        try:
            if self.exchange_mode == 'docking':
                await self.wait.until(lambda: odometry_stopped(self.odom),
                                      'Stopped carrier', sim=3.0, wall=20.0)
                pose = self.odom.pose.pose
                self.dock_origin = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
                await self.stop_servo(guard=self.guard)
                self.set_collab('SWAPPING', rec_lin=0.0, clear=False)
            else:
                await self.wait.until(lambda: self.odom is not None and self.feedback.get('carrier') is not None,
                                      'Moving carrier telemetry', sim=4.0, wall=25.0)
                self.set_collab('APPROACH_CURVE', rec_lin=0.26, clear=False)

            if self.preparing:
                await self.wait.until(lambda: not self.preparing, 'Arm startup positioning',
                                      sim=20.0, wall=90.0, guard=self.guard)
            if not self.arm_prepared:
                await self.check_controllers('gripper_controller', 'gripper_force_controller')
                self.arm_from_world = (await self.wait.until(self.arm_transform, 'Workstation arm TF',
                                                             guard=self.guard)).transform
                await self.wait.until(
                    lambda: self.move_client.service_is_ready() and self.cartesian_state is not None,
                    'Cartesian controller ready', guard=self.guard)
                await self.wait_cartesian_settled(guard=self.guard)
                await self.fingers_to((self.open_pos, self.open_pos),
                                      0.55 if self.industrial_gripper else 2.0)
                await self.move(MoveCartesian.Request.READY, duration=3.5 if self.rapid_cycle else 10.0)
                self.arm_prepared = True

            t_cap = self.wait.now
            seats, seen, models, pairs = await self.capture()
            dt_cap = self.wait.now - t_cap
            occupied = {key: view.state if view else 'empty' for key, view in seen.items()}
            self.stage(f'Optical occupancy {occupied} ({dt_cap:.2f} sim s)')

            for index, (src, dst) in enumerate(pairs):
                # At the charger, cross high above the carrier bay between opposite slots
                # so joint A1 stays well inside its limits.
                if index and self.station.name == 'charger':
                    await self.over_seat(self.physical_seat('bay'), 'Empty transition over bay')
                model = models.pop(src)
                state = seen[src].state
                await self.pick_place(model, state, src, dst, seats)
                models[dst] = model
                seen[dst] = seen[src]
                seen[src] = None

            # Park over a fixed support so the carrier path is completely clear and
            # the arm is immediately ready for the next cycle (no HOME detour).
            if self.station.name == 'charger':
                # After placing onto bay, swing back over the empty slot that was just picked from.
                park_key = pairs[-1][0]
                await self.over_seat(seats[park_key], f'Park arm above {park_key}')

            event = 'SWAP_COMPLETED' if self.station.name == 'machine' else 'RECHARGE_COMPLETED'
            self.set_collab('IDLE', rec_lin=0.0, clear=True)
            self.stage(
                f'{event} | station total {self.wait.now - t0_sim:.2f} sim s / '
                f'{time.monotonic() - t0_wall:.2f} real s')
            goal.succeed()
            return ExchangeCartridges.Result(event=event, detail='Deposits and park verified')
        except (RuntimeError, ValueError, TransformException) as error:
            self.fault = True
            self.servo_target_fn = None
            if self.servo_engaged:
                self.send_servo_stop()
            self.set_collab('FAULT', rec_lin=0.0, clear=False)
            self.get_logger().error(f'Cycle {self.latest_cycle} exchange stopped: {error}')
            if self.halt_client.service_is_ready():
                self.halt_client.call_async(Trigger.Request())
            if self.active_gripper_goal:
                self.active_gripper_goal.cancel_goal_async()
            if self.force_active:
                safe_force = [0.0, 0.0] if self.releasing else list(GRASP_EFFORT)
                self.force.publish(Float64MultiArray(data=safe_force))
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
            return ExchangeCartridges.Result(event='FAULT', detail=str(error))
        finally:
            self.servo_target_fn = None
            self.busy = False
            self.goal = None


def main():
    rclpy.init()
    node = StationExchange()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.create_task(node.prepare_arm)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
