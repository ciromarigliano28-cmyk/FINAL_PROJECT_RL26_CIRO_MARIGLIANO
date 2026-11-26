#!/usr/bin/env python3
"""Execute the two physical pick-and-place operations of one station."""

from collections import deque
import math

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
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from cartridge_sim.action import ExchangeCartridges
from cartridge_sim.srv import CartesianStatus, MoveCartesian, SetPayload
from cartridge_cycle.geometry import (CORNERS, axis_error, footprint, measured_carrier_seat, on_seat, rotation,
                                      stamp_ns, xyz, yaw_of)
from cartridge_cycle.layout import (CARTRIDGE_MODELS, CARRY_HEIGHT, CHARGED, HANDLE_OFFSET,
                                    SPENT, STATIONS, rotate_xy, wrap)
from cartridge_cycle.overhead import Projection, detect, draw_snapshot, stable_snapshot
from cartridge_cycle.runtime import PoseFeedback, Stable, Wait, latest_message, odometry_stopped
from cartridge_cycle.vision_overlay import VisionOverlay


OPEN = -0.016
GRASP_EFFORT = (1.35, 1.55)
TRAVEL_CLEARANCE = 0.900
TRAVEL_RESERVE = 0.035
MAX_CARRY_HEIGHT = CARRY_HEIGHT + 0.055
HANDLE_BOX = np.array([(x, HANDLE_OFFSET[1] + y, HANDLE_OFFSET[2] + z)
                       for x in (-0.062, 0.062) for y in (-0.014, 0.014)
                       for z in (-0.012, 0.012)])


class StationExchange(Node):
    def __init__(self):
        super().__init__('station_exchange')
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
        self.feedback = PoseFeedback(self)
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
        self.force_active = False
        self.releasing = False
        self.active_gripper_goal = None
        self.reference = None
        self.settled_stamp = 0
        self.dock_origin = None
        self.latest_cycle = 0
        self.create_subscription(Odometry, '/carrier/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_state_broadcaster/joint_states',
                                 self.on_joints, qos_profile_sensor_data)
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

    def on_odom(self, message):
        self.odom_samples.append(message)

    @property
    def odom(self):
        return latest_message(self, self.odom_samples, 0.35)

    def on_joints(self, message):
        self.joint_samples.append(message)

    def positions(self, names):
        joints = latest_message(self, self.joint_samples, 0.25)
        if joints is None:
            return None
        values = dict(zip(joints.name, joints.position))
        if any(name not in values or not math.isfinite(values[name]) for name in names):
            return None
        return np.array([values[name] for name in names]), stamp_ns(joints.header.stamp)

    def accept(self, request):
        if self.busy or self.fault or request.cycle <= self.latest_cycle:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def cancel(self, _goal):
        return CancelResponse.ACCEPT

    def stage(self, text):
        self.get_logger().info(f'Cycle {self.latest_cycle} | {text}')
        self.goal.publish_feedback(ExchangeCartridges.Feedback(stage=text))

    def guard(self):
        if self.goal.is_cancel_requested:
            raise RuntimeError('Exchange canceled')
        odom = self.odom
        if not odometry_stopped(odom):
            raise RuntimeError('Carrier motion or stale odometry during exchange')
        x, y, heading = self.dock_origin
        pose = odom.pose.pose
        if (math.hypot(pose.position.x-x, pose.position.y-y) > 0.008
                or abs(wrap(yaw_of(pose.orientation) - heading)) > 0.025):
            raise RuntimeError('Carrier left its stopped docking position')

    async def capture(self):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.stage('Overhead vision ON')
        self.overhead.set_active(True)
        started = self.get_clock().now().nanoseconds
        image = info = previous = None
        used = 0
        failure = 'waiting for image and CameraInfo'

        def on_image(msg):
            nonlocal image
            image = msg

        def on_info(msg):
            nonlocal info
            info = msg

        def read():
            nonlocal used, previous, failure
            if info is None or image is None or (image.width, image.height) != (info.width, info.height):
                return None
            stamp = stamp_ns(image.header.stamp)
            if stamp <= max(used, started) or not self.feedback.fresh(stamp, 0.55):
                return None
            used = stamp
            pixels = None

            def preview(status, observed=None, accepted=False):
                if pixels is not None and (accepted or self.overhead.wants_frame(image.header)):
                    frame = draw_snapshot(pixels, projection, observed) if observed else pixels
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
                observed = detect(pixels, projection, self.station)
            except (TransformException, ValueError, cv2.error, CvBridgeError) as error:
                previous = None
                failure = str(error)
                preview(failure)
                return None
            consistent = stable_snapshot(previous, observed)
            previous = observed
            if not consistent:
                preview('Confirming the snapshot on the next frame', observed)
                return None
            seats, seen = observed
            occupied = {key: view.state if view else 'empty' for key, view in seen.items()}
            try:
                pairs = self.exchange_pairs(occupied)
                models = self.check_snapshot(seats, seen)
            except RuntimeError as error:
                failure = str(error)
                preview(failure, observed)
                return None
            preview('Snapshot accepted', observed, accepted=True)
            return seats, seen, models, pairs

        subscriptions = [
            self.create_subscription(Image, 'overhead/image_raw', on_image, qos),
            self.create_subscription(CameraInfo, 'overhead/camera_info', on_info, qos),
        ]
        try:
            snapshot = await self.wait.until(read, 'Overhead snapshot', sim=8.0, wall=45.0,
                                             guard=self.guard)
            seats, seen, _, _ = snapshot
            targets = ', '.join(f'{name} {seen[name].state if seen[name] else "empty"} '
                                f'at ({seat.x:.3f}, {seat.y:.3f}) m'
                                for name, seat in seats.items())
            self.stage(f'Overhead snapshot accepted {image.width}x{image.height} | {targets}')
            return snapshot
        except RuntimeError as error:
            raise RuntimeError(f'{error}. Last camera diagnostic: {failure}') from error
        finally:
            for subscription in subscriptions:
                self.destroy_subscription(subscription)
            self.overhead.set_active(False)
            self.stage('Overhead vision OFF')

    def physical_seat(self, name):
        if name in self.station.seats:
            return self.station.seats[name]
        carrier = self.feedback.get('carrier')
        if carrier is None:
            raise RuntimeError('Missing measured carrier pose')
        return measured_carrier_seat(carrier, name)

    def check_snapshot(self, seats, observed):
        """Use simulation feedback to associate identities and check real clearance."""
        bodies = {name: self.feedback.get(name) for name in CARTRIDGE_MODELS}
        if any(body is None for body in bodies.values()):
            raise RuntimeError('Cartridge verification poses are missing')
        assigned = {}
        for key, seat in seats.items():
            actual_seat = self.physical_seat(key)
            if (math.hypot(seat.x-actual_seat.x, seat.y-actual_seat.y) > 0.023
                    or abs(axis_error(seat.yaw, actual_seat.yaw)) > 0.07):
                raise RuntimeError(f'Camera and measured seat disagree at {key}')
            models = [name for name, body in bodies.items() if on_seat(body, actual_seat)]
            view = observed[key]
            if not models and view is None:
                continue
            if len(models) != 1 or view is None:
                raise RuntimeError(f'Occupancy could not be verified at {key}')
            model = models[0]
            if np.linalg.norm(bodies[model].p[:2] - (view.x, view.y)) > 0.025:
                raise RuntimeError(f'Camera grasp position disagrees at {key}')
            assigned[key] = model
        return assigned

    def exchange_pairs(self, occupied):
        if self.station.name == 'machine':
            if occupied != {'bay_a': CHARGED, 'bay_b': 'empty', 'machine': SPENT}:
                raise RuntimeError(f'Machine is waiting for spent in the socket and charged in A, saw {occupied}')
            return [('machine', 'bay_b'), ('bay_a', 'machine')]
        slots = self.station.seats
        ready = [key for key in slots if occupied[key] == CHARGED]
        free = [key for key in slots if occupied[key] == 'empty']
        if (occupied['bay_a'] != 'empty' or occupied['bay_b'] != SPENT
                or len(ready) != 1 or len(free) != 1):
            raise RuntimeError(f'Charger is waiting for one charged slot, one free slot and spent in B, saw {occupied}')
        return [('bay_b', free[0]), (ready[0], 'bay_a')]

    async def service(self, client, message, label, guard=None):
        await self.wait.until(client.service_is_ready, label + ' service', guard=guard)
        future = client.call_async(message)
        try:
            return await self.wait.result(future, label, sim=8.0, wall=45.0, guard=guard)
        finally:
            if not future.done():
                client.remove_pending_request(future)

    async def settled(self, guard, min_stamp=0):
        future = self.status_client.call_async(CartesianStatus.Request())
        def checked():
            nonlocal future
            if not future.done():
                return None
            response = future.result()
            if response.settled and stamp_ns(response.stamp) >= min_stamp:
                return response
            future = self.status_client.call_async(CartesianStatus.Request())
            return None
        try:
            response = await self.wait.until(checked, 'Cartesian settling', sim=32.0, wall=180.0,
                                             guard=guard)
            self.settled_stamp = stamp_ns(response.stamp)
        finally:
            if not future.done():
                self.status_client.remove_pending_request(future)

    async def admit_move(self, request, guard):
        await self.wait.until(
            lambda: self.status_client.service_is_ready() and self.move_client.service_is_ready(),
            'Cartesian services', sim=8.0, wall=45.0, guard=guard)
        client = self.status_client
        future = client.call_async(CartesianStatus.Request())
        deferred = False

        def advance():
            nonlocal client, future, deferred
            if not future.done():
                return False
            response = future.result()
            if client is self.move_client:
                if response.accepted:
                    return True
                if not response.retryable:
                    raise RuntimeError(response.message)
                if not deferred:
                    self.stage(f'Cartesian admission deferred | {response.message}')
                    deferred = True
            elif response.settled:
                request.tcp.header.stamp = response.stamp
                client = self.move_client
                future = client.call_async(request)
                return False

            client = self.status_client
            future = client.call_async(CartesianStatus.Request())
            return False

        try:
            await self.wait.until(advance, 'Cartesian motion admission', sim=32.0,
                                  wall=180.0, guard=guard)
        finally:
            if not future.done():
                client.remove_pending_request(future)

    async def move(self, mode, p=None, yaw=None, duration=4.0, carrying=False,
                   measured_start=False, guard=None, model=None):
        def motion_guard():
            self.guard()
            if guard:
                guard()
        request = MoveCartesian.Request(mode=mode, duration=duration, carrying=carrying,
                                       measured_start=measured_start)
        if p is not None:
            arm = self.arm_from_world
            axes = rotation(arm.rotation)
            arm_p = xyz(arm.translation) + axes @ p
            arm_yaw = wrap(yaw + yaw_of(arm.rotation))
            target = PoseStamped()
            target.header.frame_id = self.station.arm_frame
            target.pose.position.x, target.pose.position.y, target.pose.position.z = map(float, arm_p)
            target.pose.orientation.x = math.cos(arm_yaw/2)
            target.pose.orientation.y = math.sin(arm_yaw/2)
            target.pose.orientation.w = 0.0
            request.tcp = target
        await self.admit_move(request, motion_guard)
        await self.settled(motion_guard)
        if p is not None:
            self.reference = np.array(p), yaw
        if model is not None:
            return await self.settled_pair(model, motion_guard)

    async def fingers_to(self, positions, duration):
        await self.wait.until(self.gripper.server_is_ready, 'Gripper action', guard=self.guard)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.fingers
        point = JointTrajectoryPoint(positions=list(positions))
        point.time_from_start.sec = duration
        goal.trajectory.points = [point]
        handle = await self.wait.result(self.gripper.send_goal_async(goal), 'Gripper goal',
                                        guard=self.guard)
        if not handle.accepted:
            raise RuntimeError('Gripper goal rejected')
        self.active_gripper_goal = handle
        outcome = await self.wait.result(handle.get_result_async(), 'Gripper action result',
                                         sim=10, guard=self.guard)
        self.active_gripper_goal = None
        if (outcome.status != GoalStatus.STATUS_SUCCEEDED
                or outcome.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f'Gripper action failed: {outcome.result.error_string}')

    async def check_controllers(self, active, inactive):
        response = await self.service(self.controllers, ListControllers.Request(),
                                      'Controller state confirmation', self.guard)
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
        await self.check_controllers(active, inactive)
        self.force_active = enabled
        if enabled:
            await self.wait.until(lambda: self.force.get_subscription_count() > 0,
                                  'Finger effort subscriber', guard=self.guard)

    async def grip(self):
        await self.fingers_to((0.010, 0.006), 3)
        await self.switch_force(True)
        for command in ((0.40, 0.60), GRASP_EFFORT):
            stable = Stable(0.30)
            started = self.get_clock().now().nanoseconds
            def engaged():
                self.force.publish(Float64MultiArray(data=list(command)))
                sample = self.positions(self.fingers)
                return sample and sample[1] > started and stable.update(
                    sample[0], sample[1], lambda a, b: np.max(abs(a - b)) < 0.0008)
            await self.wait.until(engaged, 'Finger force settling', sim=5, guard=self.guard)
        self.stage(f'Gripper force settled at {GRASP_EFFORT[0]:.2f}/{GRASP_EFFORT[1]:.2f} N')

    async def open_grip(self, support):
        self.releasing = True
        started = self.wait.now
        stable = Stable(0.30)
        def opened():
            sample = self.positions(self.fingers)
            if sample is None:
                return False
            q, stamp = sample
            limit = min(4.0, 0.8 + 1.2 * (self.wait.now-started))
            forces = -np.clip(0.35 + 500*(q - OPEN), 0, limit)
            self.force.publish(Float64MultiArray(data=forces.tolist()))
            ok = q if np.max(abs(q - OPEN)) < 0.001 else None
            return stable.update(ok, stamp, lambda a, b: np.max(abs(a-b)) < 0.001)
        await self.wait.until(opened, 'Open fingers under effort', sim=6, guard=support)
        await self.switch_force(False)
        self.releasing = False
        await self.fingers_to((OPEN, OPEN), 2)

    def paired(self, model):
        result = self.feedback.pair(model, self.buffer, self.tcp_frame)
        if result is None:
            raise RuntimeError(f'Missing synchronized cartridge/TCP feedback for {model}')
        return result

    async def settled_pair(self, model, guard, frame=None):
        return await self.wait.until(
            lambda: self.feedback.pair(model, self.buffer, frame or self.tcp_frame,
                                       min_stamp=self.settled_stamp, max_age=0.25),
            f'{model}: synchronized pose after Cartesian settling', sim=2.0, wall=20.0, guard=guard)

    async def set_payload(self, model, state, guard):
        def payload_guard():
            self.guard()
            guard()

        await self.settled(payload_guard)
        body, tip = await self.settled_pair(model, payload_guard, self.payload_frame)
        # The controller must have observed the timestamp used by SetPayload.
        await self.settled(payload_guard, min_stamp=body.stamp)
        mass = 0.0 if state == 'empty' else self.cartridge_mass
        request = SetPayload.Request(state=state, mass=mass)
        request.center.header.frame_id = self.payload_frame
        request.center.header.stamp = Time(nanoseconds=body.stamp).to_msg()
        if mass:
            center = tip.r.T @ (body.p + body.r @ self.cartridge_com - tip.p)
            request.center.point.x, request.center.point.y, request.center.point.z = map(float, center)
        response = await self.service(self.payload_client, request, 'Set payload', payload_guard)
        if not response.success:
            raise RuntimeError(response.message)
        await self.settled(payload_guard)
        await self.settled_pair(model, payload_guard)

    @staticmethod
    def jaw_heading(seat):
        # The station fixtures and the carrier guides select the joint branch.
        return seat.yaw

    async def over_seat(self, seat):
        self.stage('Cartesian travel with empty gripper')
        await self.move(MoveCartesian.Request.ARC, (seat.x, seat.y, CARRY_HEIGHT),
                        self.jaw_heading(seat), duration=9.0)

    async def pick_place(self, model, view, src, dst, seats):
        source, dest = seats[src], seats[dst]
        self.stage(f'Pick {view.state} {model} from {src}')
        jaw = self.jaw_heading(source) + axis_error(view.yaw, source.yaw)
        dx, dy = rotate_xy(*HANDLE_OFFSET[:2], view.yaw)
        p = np.array([view.x + dx, view.y + dy, CARRY_HEIGHT])
        await self.move(MoveCartesian.Request.ARC, p, jaw, duration=9.0)
        p[2] = source.z + HANDLE_OFFSET[2] + 0.014
        measured, tcp = await self.move(MoveCartesian.Request.LINEAR, p, jaw, duration=4.5, model=model)
        if not on_seat(measured, self.physical_seat(src)):
            raise RuntimeError(f'{model} no longer on {src}')
        delta = measured.handle - tcp.p
        if np.linalg.norm(delta[:2]) > 0.024 or not -0.033 <= delta[2] <= 0.003:
            raise RuntimeError(f'Grasp alignment out of bounds ({delta*1000} mm)')
        ref, _ = self.reference
        measured, tcp = await self.move(MoveCartesian.Request.LINEAR, ref + delta,
                                        jaw + axis_error(measured.yaw, tcp.yaw), duration=1.6,
                                        carrying=True, model=model)
        if (np.linalg.norm(measured.handle - tcp.p) > 0.008
                or abs(axis_error(measured.yaw, tcp.yaw)) > 0.052):
            raise RuntimeError('TCP did not reach the measured grip centre')
        await self.grip()
        p, jaw = self.reference
        p = p.copy()
        p[2] = max(p[2] + 0.072, min(p[2] + 0.080, CARRY_HEIGHT))
        measured, tcp = await self.move(MoveCartesian.Request.LINEAR, p, jaw, duration=4.5,
                                        carrying=True, model=model)
        _, low, _ = footprint(measured, self.physical_seat(src))
        if low < 0.015 or np.linalg.norm(measured.handle - tcp.p) > 0.028:
            raise RuntimeError(f'Lift could not be verified for {model}')
        grasp = tcp.r.T @ (measured.handle - tcp.p)
        self.stage(f'Lift verified for {model}')

        peak_drift = peak_tilt = 0.0

        def holding():
            nonlocal peak_drift, peak_tilt
            cartridge, tool = self.paired(model)
            grip = tool.r.T @ (cartridge.handle - tool.p)
            drift = float(np.linalg.norm(grip - grasp))
            tilt = math.degrees(math.acos(np.clip(cartridge.r[2, 2], -1.0, 1.0)))
            peak_drift = max(peak_drift, drift)
            peak_tilt = max(peak_tilt, tilt)
            if drift > 0.018 or cartridge.r[2, 2] < 0.990:
                raise RuntimeError(f'{model}: grasp drift {drift * 1000:.1f} mm (limit 18.0 mm), '
                                   f'tilt {tilt:.1f} deg (limit 8.1 deg)')
            return cartridge, tool

        await self.set_payload(model, 'spent' if view.state == SPENT else 'new', holding)

        def lowest_corner(cartridge):
            return float(min(CORNERS @ cartridge.r[2] + cartridge.p[2]))

        # Leave room for tracking error as the arm accelerates into the arc.
        required_height = TRAVEL_CLEARANCE + TRAVEL_RESERVE
        for attempt in range(3):
            measured, tcp = holding()
            height = lowest_corner(measured)
            ref, jaw = self.reference
            if height >= required_height and ref[2] >= CARRY_HEIGHT:
                break
            z = min(MAX_CARRY_HEIGHT, max(CARRY_HEIGHT, ref[2] + required_height - height + 0.003))
            if attempt == 2 or z <= ref[2]:
                raise RuntimeError(f'{model}: lowest corner {height * 1000:.1f} mm before travel, '
                                   f'need {required_height * 1000:.1f} mm')
            await self.move(MoveCartesian.Request.LINEAR, (ref[0], ref[1], z), jaw,
                            duration=4.5, carrying=True, guard=holding, model=model)
        self.stage(f'Travel clearance verified for {model}: lowest corner {height * 1000:.1f} mm')

        def travel_guard():
            cartridge, _ = holding()
            low = lowest_corner(cartridge)
            if low < TRAVEL_CLEARANCE:
                raise RuntimeError(f'{model}: lowest corner {low * 1000:.1f} mm during travel, '
                                   f'minimum {TRAVEL_CLEARANCE * 1000:.1f} mm')

        jaw_at_dest = self.jaw_heading(dest) - axis_error(measured.yaw, tcp.yaw)
        difference = measured.p - tcp.p
        ox, oy = rotate_xy(*difference[:2], wrap(jaw_at_dest - tcp.yaw))
        target = (dest.x - ox, dest.y - oy, ref[2])
        peak_drift = peak_tilt = 0.0
        self.stage(f'Transfer {model} to {dst}')
        await self.move(MoveCartesian.Request.ARC, target, jaw_at_dest, duration=11.0,
                        carrying=True, guard=travel_guard, model=model)
        self.stage(f'Transfer verified for {model} | peak grasp drift {peak_drift * 1000:.1f} mm, '
                   f'tilt {peak_tilt:.1f} deg')
        await self.deposit(model, dst, dest, holding)
        self.stage(f'Placement PASS: {model} in {dst}, supported and gripper clear')

    async def deposit(self, model, name, dest, holding):
        for attempt in range(4):
            body, _ = holding()
            physical = self.physical_seat(name)
            margin, low, _ = footprint(body, physical)
            error = np.array([dest.x, dest.y]) - body.p[:2]
            yaw_step = -axis_error(body.yaw, dest.yaw)
            if margin >= 0.005 and np.linalg.norm(error) < 0.012 and abs(yaw_step) < math.radians(3):
                break
            if attempt == 3 or np.linalg.norm(error) > 0.050 or low + physical.z < physical.lip + 0.008:
                raise RuntimeError(f'{name}: could not centre the measured footprint')
            ref, yaw = self.reference
            shift = error * min(1.0, 0.018 / max(1e-6, np.linalg.norm(error)))
            await self.move(MoveCartesian.Request.LINEAR, ref + np.append(shift, 0.0),
                            yaw + np.clip(yaw_step, -0.05, 0.05),
                            duration=2.5, carrying=True, guard=holding, model=model)

        def descent_guard():
            body, _ = holding()
            margin, low, high = footprint(body, self.physical_seat(name))
            if margin < 0.001 or low < -0.003:
                raise RuntimeError(f'{name}: unsafe descent margin={margin:.4f} m low={low:.4f} m')
            return low, high

        # Move continuously from the measured height to just above the seat.
        # Recheck the actual height at rest before a small terminal correction.
        for attempt in range(4):
            low, high = descent_guard()
            if low <= 0.004 and high <= 0.022:
                break
            drop = low - 0.003 if attempt == 0 else min(0.005, low - 0.002)
            if attempt == 3 or drop <= 0.0 or high - low > 0.020:
                raise RuntimeError(f'{name}: could not reach release height '
                                   f'(lowest {low * 1000:.1f} mm, highest {high * 1000:.1f} mm)')
            if attempt == 0:
                self.stage(f'Smooth descent into {name} | {drop * 1000:.1f} mm from measured pose')
            ref, yaw = self.reference
            await self.move(MoveCartesian.Request.DESCEND, ref - [0, 0, drop], yaw,
                            duration=1.6, carrying=True, guard=descent_guard, model=model)

        def support():
            self.guard()
            body = self.feedback.get(model)
            if body is None:
                raise RuntimeError('Lost cartridge feedback during release')
            margin, low, high = footprint(body, self.physical_seat(name))
            if margin < -0.003 or low < -0.004 or high > 0.025:
                raise RuntimeError(f'{model} lost support during release')
            return body

        await self.open_grip(support)
        released = Stable(0.30)

        def contacting_floor():
            body = support()
            _, low, _ = footprint(body, self.physical_seat(name))
            return released.update(body.p if low < 0.002 else None, body.stamp,
                                   lambda a, b: np.linalg.norm(a-b) < 0.0015)

        await self.wait.until(contacting_floor, 'Supported release', sim=5, guard=self.guard)
        await self.set_payload(model, 'empty', support)
        for attempt in range(4):
            body, tool = self.paired(model)
            bounds = (HANDLE_BOX @ body.r.T + body.p - tool.p) @ tool.r
            sample = self.positions(self.fingers)
            if sample is None or np.max(abs(sample[0] - OPEN)) > 0.0015:
                raise RuntimeError('Fingers not fully open at disengagement')
            q = sample[0]
            lower = float(bounds[:, 1].max()) - (0.020-q[1]) + 0.003
            upper = float(bounds[:, 1].min()) - (-0.020+q[0]) - 0.003
            if lower <= 0 <= upper:
                break
            if lower > upper or attempt == 3:
                raise RuntimeError('Handle-to-hook clearance could not be verified')
            shift = tool.r @ [0, np.clip(np.clip(0.0, lower, upper), -0.008, 0.008), 0]
            shift[2] = 0.0
            await self.move(MoveCartesian.Request.LINEAR, tool.p + shift, tool.yaw,
                            duration=2.5, measured_start=True, guard=support, model=model)

        _, tool = self.paired(model)
        retreat = tool.p.copy()
        # Lift straight up with the open fingers before changing orientation.
        retreat[2] = max(CARRY_HEIGHT, tool.p[2] + 0.075)
        await self.move(MoveCartesian.Request.LINEAR, retreat, tool.yaw,
                        duration=5.0, measured_start=True, guard=support, model=model)
        stable = Stable(0.55)
        def supported():
            body = support()
            corners = CORNERS @ body.r.T + body.p
            return stable.update(corners if on_seat(body, self.physical_seat(name)) else None,
                                 body.stamp, lambda a, b: np.linalg.norm(a-b, axis=1).max() < 0.0015)
        await self.wait.until(supported, 'Final cartridge support', sim=5, guard=self.guard)

    async def execute(self, goal):
        self.goal = goal
        self.latest_cycle = goal.request.cycle
        try:
            await self.wait.until(lambda: odometry_stopped(self.odom),
                                  'Stopped carrier', sim=3, wall=20)
            pose = self.odom.pose.pose
            self.dock_origin = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
            await self.check_controllers('gripper_controller', 'gripper_force_controller')
            self.arm_from_world = (await self.wait.until(self.arm_transform, 'Workstation arm TF',
                                                        guard=self.guard)).transform
            await self.wait.until(self.status_client.service_is_ready, 'Arm services', guard=self.guard)
            await self.settled(self.guard)
            seats, seen, models, pairs = await self.capture()
            occupied = {key: view.state if view else 'empty' for key, view in seen.items()}
            self.stage(f'Optical occupancy {occupied}')

            await self.fingers_to((OPEN, OPEN), 3)
            await self.move(MoveCartesian.Request.READY, duration=12.0)
            for index, (src, dst) in enumerate(pairs):
                if index and self.station.name == 'charger':
                    await self.over_seat(seats['bay_b'])
                await self.pick_place(models[src], seen[src], src, dst, seats)
            if self.station.name == 'charger':
                await self.over_seat(seats['bay_b'])
            x, y, _, yaw = self.station.mount
            dx, dy = rotate_xy(0, 0.73, yaw)
            await self.move(MoveCartesian.Request.ARC, (x+dx, y+dy, CARRY_HEIGHT), yaw, duration=9.0)
            await self.move(MoveCartesian.Request.HOME, duration=12.0)
            def home():
                sample = self.positions(self.arm_joints)
                return sample is not None and np.max(abs(sample[0])) <= 0.045
            await self.wait.until(home, 'Measured home position', sim=5, guard=self.guard)
            event = 'SWAP_COMPLETED' if self.station.name == 'machine' else 'RECHARGE_COMPLETED'
            self.stage(event)
            goal.succeed()
            return ExchangeCartridges.Result(event=event, detail='Deposits and home verified')
        except (RuntimeError, ValueError, TransformException) as error:
            self.fault = True
            self.get_logger().error(f'Cycle {self.latest_cycle} exchange stopped: {error}')
            if self.halt_client.service_is_ready():
                self.halt_client.call_async(Trigger.Request())
            if self.active_gripper_goal:
                self.active_gripper_goal.cancel_goal_async()
            # Keep the measured grasp command on a failed transfer.
            if self.force_active:
                safe_force = [0.0, 0.0] if self.releasing else list(GRASP_EFFORT)
                self.force.publish(Float64MultiArray(data=safe_force))
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
            return ExchangeCartridges.Result(event='FAULT', detail=str(error))
        finally:
            self.busy = False
            self.goal = None

    def arm_transform(self):
        try:
            return self.buffer.lookup_transform(self.station.arm_frame, 'world', Time())
        except TransformException:
            return None


def main():
    rclpy.init()
    node = StationExchange()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
