#!/usr/bin/env python3
"""Coordinate Nav2, local docking, cartridge processing and both stations."""

from collections import deque
import math
from statistics import median
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from cartridge_sim.action import ExchangeCartridges
from cartridge_sim.msg import CollabArmStatus, CollabCarrierState
from cartridge_cycle.geometry import footprint, measured_carrier_seat, on_seat, stamp_ns, yaw_of
from cartridge_cycle.layout import (CARRIER_START, CARTRIDGE_MODELS, CHARGED, CHARGER,
                                    DOCK_FINAL_ADVANCE, MACHINE, SPENT, STATIONS,
                                    rotate_xy, wrap)
from cartridge_cycle.plant import Plant
from cartridge_cycle.runtime import PoseFeedback, Stable, Wait, latest_message, odometry_stopped
from docking_timing import target_stale
from visual_dock import VisualDock, align_heading, steering


def flyby_entry_pose(station):
    """Nav2 approach target at the start of the curved fly-by corridor."""
    mx, my, _, myaw = station.mount
    if station.name == MACHINE.name:
        u, v, lyaw = -1.75, -0.65, 0.55   # world (1.75, -0.50, +32 deg)
    else:
        u, v, lyaw = -1.48, +0.65, -0.60  # world (-2.47, -0.50, +146 deg)
    dx, dy = rotate_xy(u, v, myaw)
    return mx + dx, my + dy, wrap(myaw + lyaw)


def flyby_bezier_points(station, count=80):
    """Smooth cubic Bezier curve in station-local (u, v) from curve entry to reach apex."""
    if station.name == MACHINE.name:
        p0, p1, p2, p3 = (-1.75, -0.65), (-1.28, -0.32), (-0.98, -0.04), (-0.74, -0.04)
    else:
        p0, p1, p2, p3 = (-1.48, +0.65), (-1.14, +0.34), (-0.96, +0.02), (-0.74, +0.02)
    points = []
    for i in range(count + 1):
        s = i / count
        om = 1.0 - s
        u = om**3 * p0[0] + 3 * om**2 * s * p1[0] + 3 * om * s**2 * p2[0] + s**3 * p3[0]
        v = om**3 * p0[1] + 3 * om**2 * s * p1[1] + 3 * om * s**2 * p2[1] + s**3 * p3[1]
        points.append((u, v))
    return points


def dock_goal_in_odom(goal, transform):
    x, y, yaw = goal
    angle = yaw_of(transform.rotation)
    dx, dy = rotate_xy(x, y, angle)
    return transform.translation.x + dx, transform.translation.y + dy, wrap(angle + yaw)


def in_dock_handoff_range(goal, pose):
    x, y, yaw = goal
    forward, side = rotate_xy(x - pose.position.x, y - pose.position.y, -yaw)
    return (-0.035 <= forward <= 0.085 and abs(side) <= 0.040
            and abs(wrap(yaw - yaw_of(pose.orientation))) <= math.radians(4))


class IndustrialCycle(VisualDock):
    def __init__(self):
        super().__init__('industrial_cycle')
        self.wait = Wait(self)
        self.feedback = PoseFeedback(self, on_update=self.wait.notify)
        self.plant = Plant(self, self.feedback)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cycles = self.declare_parameter('max_cycles', 0).value
        if self.cycles < 0:
            raise ValueError('max_cycles must be >= 0')
        self.exchange_mode = self.declare_parameter('exchange_mode', 'docking').value
        if self.exchange_mode not in ('docking', 'flyby'):
            raise ValueError(f'Unsupported exchange_mode: {self.exchange_mode}')
        self.cycle = 0
        self.mode = 'locked'
        self.odom_samples = deque(maxlen=12)
        self.nav_command = None
        self.active_goal = None
        self.collab_station = ''
        self.collab_in_zone = False
        self.arm_status = {}
        self.pending_exchanges = {}
        self.nav_timeout = self.declare_parameter('navigation_timeout_sim', 120.0).value
        if not math.isfinite(self.nav_timeout) or self.nav_timeout <= 0:
            raise ValueError('navigation_timeout_sim must be positive')
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.nav_state = self.create_client(GetState, '/velocity_smoother/get_state')
        self.initialpose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.exchanges = {name: ActionClient(self, ExchangeCartridges, f'/{station.namespace}/exchange')
                          for name, station in STATIONS.items()}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, '/cycle/state', latched)
        self.vision = self.create_publisher(Bool, '/carrier/dock/vision_enabled', latched)
        self.vision.publish(Bool(data=False))
        self.collab_pub = self.create_publisher(CollabCarrierState, '/carrier/collab/state', 1)
        for name, station in STATIONS.items():
            self.create_subscription(
                CollabArmStatus, f'/{station.namespace}/collab/status',
                lambda msg, key=name: self.on_arm_status(key, msg), qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_nav_command, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/carrier/odom', self.on_odom, qos_profile_sensor_data)
        # A single output owns the carrier. Nav2 cannot move it while a KUKA is working.
        self.create_timer(0.05, self.command_gate, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.04, self.publish_collab_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_arm_status(self, station_name, message):
        self.arm_status[station_name] = (message, time.monotonic())
        self.wait.notify()

    def publish_collab_state(self):
        carrier = self.feedback.get('carrier')
        odom = self.odom
        if carrier is None:
            return
        msg = CollabCarrierState()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.station = self.collab_station
        msg.mode = self.exchange_mode
        msg.in_zone = bool(self.collab_in_zone)
        msg.pose.position.x = float(carrier.p[0])
        msg.pose.position.y = float(carrier.p[1])
        msg.pose.position.z = float(carrier.p[2])
        msg.pose.orientation.z = math.sin(carrier.yaw / 2.0)
        msg.pose.orientation.w = math.cos(carrier.yaw / 2.0)
        if odom is not None:
            vx, vy = rotate_xy(float(odom.twist.twist.linear.x), 0.0, carrier.yaw)
            msg.twist.linear.x = vx
            msg.twist.linear.y = vy
            msg.twist.angular.z = float(odom.twist.twist.angular.z)
        if self.collab_station in STATIONS:
            st = STATIONS[self.collab_station]
            msg.distance_to_station = math.hypot(
                carrier.p[0] - st.mount[0], carrier.p[1] - st.mount[1])
        self.collab_pub.publish(msg)

    def on_nav_command(self, command):
        if self.mode == 'navigation':
            self.nav_command = command, self.wait.now, time.monotonic()

    def on_odom(self, message):
        self.odom_samples.append(message)
        self.wait.notify()

    @property
    def odom(self):
        return latest_message(self, self.odom_samples, 0.45)

    def on_goal(self, message):
        if self.mode == 'vision':
            super().on_goal(message)
            self.wait.notify()

    def command_gate(self):
        if self.mode == 'locked':
            self.command.publish(Twist())
        elif self.mode == 'navigation':
            valid = self.nav_command and 0 <= self.wait.now - self.nav_command[1] <= 0.35
            valid = valid and time.monotonic() - self.nav_command[2] < 2.0
            self.command.publish(self.nav_command[0] if valid else Twist())

    def lock(self):
        self.mode = 'locked'
        self.nav_command = None
        self.command.publish(Twist())

    def event(self, state, label=''):
        text = f'{state} cycle={self.cycle}' + (f' {label}' if label else '')
        self.events.publish(String(data=text))
        self.get_logger().info(text)

    def interlock(self):
        if self.plant.fault:
            raise RuntimeError(self.plant.fault)
        # Check any background station wrap-up (e.g., buffer->machine or park in flyby mode).
        for name in list(self.pending_exchanges):
            _, future, completed, _ = self.pending_exchanges[name]
            if future.done():
                self.pending_exchanges.pop(name)
                outcome = future.result()
                if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                    detail = getattr(outcome.result, 'detail', '')
                    raise RuntimeError(f'{STATIONS[name].namespace} background wrap-up failed: {detail}')
                if outcome.result.event != completed:
                    raise RuntimeError(
                        f'{STATIONS[name].namespace} returned unexpected event {outcome.result.event}')
                self.event(completed, name)

    async def finish_pending_exchange(self, station_name):
        pending = self.pending_exchanges.pop(station_name, None)
        if pending is None:
            return
        _, future, completed, _ = pending
        station = STATIONS[station_name]
        outcome = await self.wait.result(future, f'{station.namespace} background wrap-up',
                                         sim=60.0, wall=240.0, guard=self.interlock)
        if outcome.status != GoalStatus.STATUS_SUCCEEDED:
            detail = getattr(outcome.result, 'detail', '')
            raise RuntimeError(f'{station.namespace} background wrap-up failed: {detail}')
        if outcome.result.event != completed:
            raise RuntimeError(f'{station.namespace} returned unexpected event {outcome.result.event}')
        self.event(completed, station_name)

    def stopped(self):
        return odometry_stopped(self.odom)

    async def stop_confirmed(self):
        stable = Stable(0.12)
        def still():
            if not self.stopped():
                stable.update(None, 0, None)
                return False
            stamp = Time.from_msg(self.odom.header.stamp).nanoseconds
            return stable.update(True, stamp, lambda a, b: True)
        await self.wait.until(still, 'Carrier standstill', sim=6, wall=40, guard=self.interlock)

    async def ready(self):
        await self.wait.until(
            lambda: self.wait.now > 0 and self.initialpose.get_subscription_count()
            and self.buffer.can_transform('odom', 'base_link', Time())
            and self.buffer.can_transform('map', 'world', Time()),
            'Sim clock, carrier odometry TF and AMCL pose input', sim=120, wall=180)
        # Nav2 costmaps need map -> base_link to activate. Seed AMCL first.
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = 'map'
        x, y, yaw = self.world_pose_in_map(CARRIER_START)
        initial.pose.pose.position.x, initial.pose.pose.position.y = x, y
        initial.pose.pose.orientation.z = math.sin(yaw/2)
        initial.pose.pose.orientation.w = math.cos(yaw/2)
        for index, value in ((0, 0.0225), (7, 0.0225), (35, 0.015)):
            initial.pose.covariance[index] = value
        next_pose = 0.0

        def localized():
            nonlocal next_pose
            try:
                transform = self.buffer.lookup_transform('map', 'base_link', Time()).transform
            except TransformException:
                if self.wait.now >= next_pose:
                    if next_pose == 0.0:
                        self.get_logger().info(f'Seeding AMCL at ({x:.2f}, {y:.2f}, {yaw:.2f}) in map')
                    initial.header.stamp = self.get_clock().now().to_msg()
                    self.initialpose.publish(initial)
                    next_pose = self.wait.now + 2.0
                return False
            return (math.hypot(transform.translation.x-x, transform.translation.y-y) < 0.35
                    and abs(wrap(yaw_of(transform.rotation)-yaw)) < 0.35)

        await self.wait.until(localized, 'Initial AMCL localization (map -> base_link)', sim=15, wall=95)
        self.get_logger().info('AMCL localized; waiting for Nav2 activation')
        state = None

        def nav_active():
            nonlocal state
            if state is not None and state.done() and state.result().current_state.label == 'active':
                return self.nav.server_is_ready()
            if (state is None or state.done()) and self.nav_state.service_is_ready():
                state = self.nav_state.call_async(GetState.Request())
            return False

        await self.wait.until(nav_active, 'Nav2 active', sim=120, wall=180)
        diagnosis = ''

        def inventory_ready():
            nonlocal diagnosis
            observations = {name: self.feedback.get(name) for name in (*CARTRIDGE_MODELS, 'carrier')}
            missing = [name for name, body in observations.items() if body is None]
            if missing:
                diagnosis = 'Missing fresh Gazebo poses for ' + ', '.join(missing)
                return False
            seats = {'machine': MACHINE.seats['machine'],
                     'bay': measured_carrier_seat(observations['carrier'], 'bay'),
                     'slot_1': CHARGER.seats['slot_1']}
            failures = []
            for name, (label, seat) in zip(CARTRIDGE_MODELS, seats.items()):
                body = observations[name]
                if not on_seat(body, seat):
                    margin, low, high = footprint(body, seat)
                    failures.append(f'{name} at {label} margin {margin*1000:+.1f} mm, '
                                    f'height [{low*1000:+.1f}, {high*1000:+.1f}] mm relative to bed')
            diagnosis = ' | '.join(failures)
            return not failures

        try:
            await self.wait.until(inventory_ready, 'Initial cartridge inventory', sim=8, wall=60)
        except RuntimeError as error:
            raise RuntimeError(f'{error}. {diagnosis}') from error
        self.get_logger().info('Initial cartridge inventory verified')

    async def action(self, client, request, label, sim, guard, feedback=None):
        self.active_goal = await self.wait.result(
            client.send_goal_async(request, feedback_callback=feedback), label + ' acceptance',
            sim=8, wall=45, guard=guard)
        if not self.active_goal.accepted:
            self.active_goal = None
            raise RuntimeError(f'{label} goal rejected')
        try:
            result = await self.wait.result(self.active_goal.get_result_async(), label, sim=sim,
                                            wall=max(240, sim*12), guard=guard)
        except RuntimeError:
            self.active_goal.cancel_goal_async()
            raise
        finally:
            self.active_goal = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            detail = getattr(result.result, 'detail', '')
            raise RuntimeError(f'{label} failed (action status {result.status}) {detail}')
        return result.result

    def world_pose_in_map(self, pose):
        transform = self.buffer.lookup_transform('map', 'world', Time()).transform
        return dock_goal_in_odom(pose, transform)

    async def navigate(self, station, target_pose=None):
        self.event('NAVIGATING', station.name)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, heading = self.world_pose_in_map(target_pose or station.approach)
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        self.mode = 'navigation'
        try:
            await self.action(self.nav, goal, f'Nav2 to {station.name}',
                              self.nav_timeout, self.interlock)
        except RuntimeError:
            body = self.feedback.get('carrier')
            if body:
                self.get_logger().error(
                    f'NAV {station.name} FAILED at world=({body.p[0]:.2f},{body.p[1]:.2f},'
                    f'{math.degrees(body.yaw):.0f}deg)')
            raise
        finally:
            self.lock()
        await self.stop_confirmed()

    async def dock(self, station):
        self.event('DOCKING', station.name)
        self.collab_station = station.name
        self.collab_in_zone = True
        self.reset_tracking()
        self.mode = 'vision'
        self.vision.publish(Bool(data=True))
        used_odom_lock = False
        try:
            if station.name == CHARGER.name:
                # Short corridor at charger: lock rib pose visually, then keep
                # camera & RViz overlay active through the entire approach.
                standoff = await self.locate_station(station)
                used_odom_lock = True
            else:
                try:
                    standoff = await self.visual_standoff(station)
                except RuntimeError as error:
                    self.get_logger().warning(
                        f'Closed-loop visual docking fallback at {station.name}: {error}; '
                        f'using 3-frame visual lock + monitored approach')
                    self.lock()
                    self.reset_tracking()
                    self.mode = 'vision'
                    standoff = await self.locate_station(station)
                    used_odom_lock = True
            if used_odom_lock:
                # Keep dock camera and RViz overlay active throughout the approach.
                await self.approach_station(station, standoff)
        finally:
            self.lock()
            self.vision.publish(Bool(data=False))
        x, y, yaw = standoff
        dx, dy = rotate_xy(DOCK_FINAL_ADVANCE, 0.0, yaw)
        await self.final_approach((x + dx, y + dy, yaw))
        self.event('DOCKED', station.name)

    def visual_goal_in_odom(self):
        image_stamp = Time(nanoseconds=self.stamp, clock_type=ClockType.ROS_TIME)
        try:
            at_image = self.buffer.lookup_transform('odom', 'base_link', image_stamp)
        except TransformException:
            return None
        return dock_goal_in_odom(self.goal, at_image.transform)

    async def visual_standoff(self, station):
        observations = deque(maxlen=3)
        handoff = None

        def remember_target():
            if observations and self.stamp <= observations[-1][0]:
                return
            target = self.visual_goal_in_odom()
            if target is None:
                return
            x, y, yaw = target
            if any(self.stamp - stamp > 700_000_000 or math.hypot(x - px, y - py) > 0.045
                   or abs(wrap(yaw - heading)) > math.radians(4)
                   for stamp, (px, py, heading) in observations):
                observations.clear()
            observations.append((self.stamp, (x, y, yaw)))

        def visual_done():
            nonlocal handoff
            sim_now = self.get_clock().now().nanoseconds
            stale = self.last_received is None or target_stale(
                sim_now, self.stamp, time.monotonic(), self.last_received)
            if not stale:
                remember_target()
            self.step()
            if self.result is not None:
                return True
            if stale and self.paused_at is not None and len(observations) == 3:
                stamp, candidate = observations[-1]
                odom = self.odom
                if (stamp == self.stamp and 0 <= sim_now - stamp <= 1_000_000_000
                        and odom is not None
                        and in_dock_handoff_range(candidate, odom.pose.pose)):
                    handoff = candidate
                    self.lock()
                    self.get_logger().info('Vision lost near the pedestal; using the confirmed target in odometry')
                    return True
            return False

        await self.wait.until(visual_done, f'Visual docking at {station.name}', sim=48,
                              wall=330, guard=self.interlock)
        self.lock()
        if handoff is not None:
            await self.stop_confirmed()
            odom = self.odom
            if odom is None or not in_dock_handoff_range(handoff, odom.pose.pose):
                raise RuntimeError('Carrier left the short odometry approach envelope after stopping')
            return handoff
        if not self.success:
            raise RuntimeError(self.result)
        return await self.wait.until(self.visual_goal_in_odom, 'Odometry at docking image time',
                                     sim=2, wall=20, guard=self.interlock)

    async def locate_station(self, station):
        # The station heading defines the docking axis. The camera measures the
        # rib centre along that axis in 3 consistent frames, then switches off.
        def world_to_odom():
            try:
                return self.buffer.lookup_transform('odom', 'world', Time()).transform
            except TransformException:
                return None

        transform = await self.wait.until(world_to_odom, f'{station.name} heading in odometry',
                                          sim=3, wall=25, guard=self.interlock)
        x, y, heading = dock_goal_in_odom(station.carrier_dock, transform)
        dx, dy = rotate_xy(self.standoff - DOCK_FINAL_ADVANCE, 0.0, heading)
        expected_x, expected_y = x + dx, y + dy
        offset_x, offset_y = rotate_xy(self.standoff, 0.0, heading)
        samples = deque(maxlen=12)
        used = 0

        def measure():
            nonlocal used
            command = Twist()
            odom = self.odom
            if odom is None:
                self.command.publish(command)
                return None
            pose = odom.pose.pose
            bearing = math.atan2(expected_y - pose.position.y, expected_x - pose.position.x)
            angle = wrap(bearing - yaw_of(pose.orientation))
            command.angular.z = align_heading(angle)
            self.command.publish(command)
            if command.angular.z or not odometry_stopped(odom):
                return None
            now = self.get_clock().now().nanoseconds
            if (self.last_received is None or self.stamp <= used
                    or target_stale(now, self.stamp, time.monotonic(), self.last_received)):
                return None
            target = self.visual_goal_in_odom()
            if target is None:
                return None
            used = self.stamp
            px, py, yaw = target
            rx, ry = rotate_xy(self.standoff, 0.0, yaw)
            px, py = px + rx, py + ry
            if math.hypot(px - expected_x, py - expected_y) > 0.35:
                return None
            samples.append((used, px, py))
            matching = [(sx, sy) for stamp, sx, sy in samples if used - stamp <= 4_000_000_000
                        and math.hypot(px - sx, py - sy) <= 0.055]
            if len(matching) < 3:
                return None
            centers_x, centers_y = zip(*matching)
            self.get_logger().info(
                f'{station.name.title()} reference locked in odometry from {len(matching)} visual frames')
            return median(centers_x) - offset_x, median(centers_y) - offset_y, heading

        return await self.wait.until(measure, f'{station.name} visual reference while facing the pedestal',
                                     sim=8, wall=45, guard=self.interlock)

    async def approach_station(self, station, standoff):
        self.mode = 'local'
        aligning = False
        x, y, heading = standoff
        max_forward = 1.85 if station.name == MACHINE.name else 0.90

        def approach():
            nonlocal aligning
            command = Twist()
            odom = self.odom
            if odom is None:
                self.command.publish(command)
                return False
            pose = odom.pose.pose
            yaw = yaw_of(pose.orientation)
            dx, dy = x - pose.position.x, y - pose.position.y
            forward, side = rotate_xy(dx, dy, -heading)
            if not -0.10 <= forward <= max_forward or abs(side) > 0.40:
                raise RuntimeError(f'Carrier exceeded the {station.name} approach envelope')
            front, left = rotate_xy(dx, dy, -yaw)
            velocity, aligning, result = steering(front, left, wrap(heading - yaw), aligning)
            if velocity is None:
                raise RuntimeError(result)
            # Faster cruise in odometry while vision is off.
            scale = max(self.motion_speed_scale, 1.8) if not aligning else self.motion_speed_scale
            command.linear.x = velocity[0] * scale
            command.angular.z = velocity[1] * scale
            self.command.publish(command)
            return result is not None

        try:
            await self.wait.until(approach, f'{station.name} odometry approach to the docking axis',
                                  sim=20, wall=100, guard=self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def final_approach(self, target):
        self.mode = 'local'
        odom = await self.wait.until(lambda: self.odom, 'Dock odometry', sim=3)
        initial = odom.pose.pose.position

        def advance():
            odom = self.odom
            if odom is None:
                self.command.publish(Twist())
                return False
            pose = odom.pose.pose
            x, y, yaw = target
            error = wrap(yaw - yaw_of(pose.orientation))
            distance, side = rotate_xy(x-pose.position.x, y-pose.position.y, -yaw)
            if (distance < -0.035 or abs(side) > 0.11
                    or math.hypot(pose.position.x-initial.x, pose.position.y-initial.y) > 0.36):
                raise RuntimeError('Carrier exceeded the final docking envelope')
            if distance <= 0.010 and abs(error) < math.radians(2):
                return True
            twist = Twist()
            twist.angular.z = max(-0.35, min(0.35, 1.8*error))
            if abs(error) < math.radians(5):
                twist.linear.x = max(0.0, min(0.18, 1.4*distance))
            self.command.publish(twist)
            return False
        try:
            await self.wait.until(advance, 'Odometry final approach', sim=14, wall=100,
                                  guard=self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def leave(self, retreat_distance=0.35):
        self.collab_in_zone = False
        self.event('UNDOCKING')
        await self.wait.until(self.stopped, 'Standstill before backing away', sim=5)
        origin = self.odom.pose.pose
        heading = yaw_of(origin.orientation)
        self.mode = 'local'

        def retreat():
            odom = self.odom
            if odom is None:
                self.command.publish(Twist())
                return False
            pose = odom.pose.pose
            distance, side = rotate_xy(pose.position.x-origin.position.x,
                                       pose.position.y-origin.position.y, -heading)
            angle = wrap(heading - yaw_of(pose.orientation))
            if abs(side) > 0.10 or abs(angle) > 0.20 or distance < -(retreat_distance + 0.12):
                raise RuntimeError('Carrier exceeded odometry withdrawal bounds')
            if distance <= -retreat_distance:
                return True
            remaining = retreat_distance + distance
            command = Twist()
            command.linear.x = -min(0.34, max(0.10, 1.4 * remaining))
            command.angular.z = max(-0.28, min(0.28, 1.5 * angle))
            self.command.publish(command)
            return False

        try:
            await self.wait.until(retreat, 'Back away from pedestal', sim=14, wall=80,
                                  guard=self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def exchange(self, station, ready, completed):
        self.event(ready, station.name)
        await self.wait.until(self.exchanges[station.name].server_is_ready,
                              f'{station.namespace} action server', sim=120, wall=180, guard=self.interlock)

        def exchange_guard():
            self.interlock()
            if not self.stopped():
                raise RuntimeError('Carrier is not stationary during exchange')

        def progress(message):
            self.get_logger().info(f'{station.namespace} | {message.feedback.stage}')

        outcome = await self.action(self.exchanges[station.name],
                                    ExchangeCartridges.Goal(cycle=self.cycle),
                                    f'{station.namespace} exchange', 240, exchange_guard, progress)
        if outcome.event != completed:
            raise RuntimeError(f'{station.namespace} returned unexpected event {outcome.event}')
        self.event(completed, station.name)

    async def flyby_exchange(self, station, ready, completed):
        """Collaborative curved fly-by pass: no docking; real-time velocity coordination with KUKA."""
        await self.finish_pending_exchange(station.name)
        self.event(ready, f'{station.name} flyby')
        await self.wait.until(self.exchanges[station.name].server_is_ready,
                              f'{station.namespace} action server', sim=120, wall=180, guard=self.interlock)

        self.collab_station = station.name
        self.collab_in_zone = True
        goal_sent_ns = self.get_clock().now().nanoseconds

        def progress(message):
            self.get_logger().info(f'{station.namespace} | {message.feedback.stage}')

        goal_handle = await self.wait.result(
            self.exchanges[station.name].send_goal_async(
                ExchangeCartridges.Goal(cycle=self.cycle), feedback_callback=progress),
            f'{station.namespace} flyby goal acceptance', sim=8, wall=45, guard=self.interlock)
        if not goal_handle.accepted:
            raise RuntimeError(f'{station.namespace} flyby goal rejected')
        result_future = goal_handle.get_result_async()

        pts = flyby_bezier_points(station)
        mx, my, _, myaw = station.mount
        exit_u = -1.55 if station.name == MACHINE.name else -1.42
        departing = False
        v_smooth = 0.0
        last_sim = self.wait.now
        last_phase = ''
        self.mode = 'local'

        def curve_step():
            nonlocal departing, v_smooth, last_sim, last_phase
            if result_future.done():
                outcome = result_future.result()
                if outcome.status != GoalStatus.STATUS_SUCCEEDED:
                    detail = getattr(outcome.result, 'detail', '')
                    raise RuntimeError(f'{station.namespace} flyby exchange failed: {detail}')
                departing = True
            carrier = self.feedback.get('carrier')
            if carrier is None:
                self.command.publish(Twist())
                return False
            u, v = rotate_xy(carrier.p[0] - mx, carrier.p[1] - my, -myaw)
            lyaw = wrap(carrier.yaw - myaw)
            if u > -0.695 or abs(v) > 1.35 or u < -2.45:
                raise RuntimeError(
                    f'Carrier exceeded {station.name} flyby envelope (u={u:.2f}, v={v:.2f})')

            now_sim = self.wait.now
            dt = max(0.01, min(0.15, now_sim - last_sim))
            last_sim = now_sim

            entry = self.arm_status.get(station.name)
            fresh_status = (entry is not None and time.monotonic() - entry[1] < 1.0
                            and stamp_ns(entry[0].header.stamp) > goal_sent_ns)
            status = entry[0] if fresh_status else None
            phase = status.phase if status is not None else 'APPROACH_CURVE'
            if phase != last_phase:
                last_phase = phase
                self.get_logger().info(
                    f'COLLAB {station.name} | phase={phase} u={u:.2f} v={v:.2f} '
                    f'rec_v={status.recommended_linear_vel if status else 0.20:.3f} '
                    f'manip={status.manipulability if status else 0.0:.3f}')
            if status is not None and status.clear_to_depart:
                departing = True

            if departing:
                if u <= exit_u:
                    return True
                v_target = -0.32
            else:
                v_target = float(status.recommended_linear_vel) if status is not None else 0.22
                if v_target > 0.0:
                    rem = -0.74 - u
                    if rem <= 0.006:
                        v_target = 0.0
                    else:
                        v_target = min(v_target, max(0.015, 1.4 * rem))
                elif v_target < 0.0:
                    rem_back = u - (-0.885)
                    if rem_back <= 0.006:
                        v_target = 0.0
                    else:
                        v_target = max(v_target, -max(0.015, 1.2 * rem_back))

            max_acc = 0.45
            dv = max(-max_acc * dt, min(max_acc * dt, v_target - v_smooth))
            v_smooth += dv

            # Pure-pursuit steering along the cubic Bezier curve (forward and reverse).
            nearest = min(range(len(pts)), key=lambda i: (pts[i][0] - u)**2 + (pts[i][1] - v)**2)
            if abs(v_smooth) < 0.005:
                w_z = 0.0
            elif v_smooth > 0.0:
                target_pt = pts[-1]
                for i in range(nearest, len(pts)):
                    if math.hypot(pts[i][0] - u, pts[i][1] - v) >= 0.28:
                        target_pt = pts[i]
                        break
                lx, ly = rotate_xy(target_pt[0] - u, target_pt[1] - v, -lyaw)
                if u > -0.83 and abs(v - pts[-1][1]) < 0.06:
                    w_z = max(-0.35, min(0.35, -1.8 * lyaw))
                else:
                    d2 = max(0.04, lx * lx + ly * ly)
                    kappa = 2.0 * ly / d2
                    w_z = max(-0.55, min(0.55, max(v_smooth, 0.07) * kappa))
            else:
                target_pt = pts[0]
                for i in range(nearest, -1, -1):
                    if math.hypot(pts[i][0] - u, pts[i][1] - v) >= 0.36:
                        target_pt = pts[i]
                        break
                lx, ly = rotate_xy(target_pt[0] - u, target_pt[1] - v, -lyaw)
                d2 = max(0.06, lx * lx + ly * ly)
                kappa = 2.0 * ly / d2
                w_z = max(-0.55, min(0.55, v_smooth * kappa))

            cmd = Twist()
            cmd.linear.x = float(v_smooth)
            cmd.angular.z = float(w_z)
            self.command.publish(cmd)
            return False

        try:
            await self.wait.until(curve_step, f'{station.name} collaborative flyby pass',
                                  sim=90.0, wall=360.0, guard=self.interlock)
        except RuntimeError:
            goal_handle.cancel_goal_async()
            raise
        finally:
            self.lock()
            self.collab_in_zone = False
        await self.stop_confirmed()

        # Register background wrap-up (buffer->machine or park) so carrier navigates away in parallel!
        self.pending_exchanges[station.name] = (goal_handle, result_future, completed, self.cycle)
        self.interlock()

    async def run(self):
        trial_wall = time.monotonic()
        trial_sim = None
        try:
            self.event('INITIALIZING', f'mode={self.exchange_mode}')
            self.get_logger().info(
                f'Exchange mode: {self.exchange_mode} | '
                + (f'Running {self.cycles} complete cycles' if self.cycles
                   else 'Continuous operation enabled (max_cycles=0)'))
            await self.ready()
            trial_sim = self.wait.now
            startup_wall = time.monotonic() - trial_wall
            self.get_logger().info(f'TIMING startup | {startup_wall:.2f} real s / {trial_sim:.2f} sim s')
            while rclpy.ok(context=self.context):
                self.cycle += 1
                cycle_wall, cycle_sim = time.monotonic(), self.wait.now

                async def timed(label, coro):
                    w0, s0 = time.monotonic(), self.wait.now
                    result = await coro
                    self.get_logger().info(
                        f'TIMING cycle={self.cycle} {label} | '
                        f'{time.monotonic() - w0:.2f} real s / {self.wait.now - s0:.2f} sim s')
                    return result

                async def wait_plant(predicate, label):
                    if not predicate():
                        self.get_logger().info(f'Waiting for {label} | inventory={self.plant.last}')
                    await self.wait.until(predicate, label, sim=920, wall=3600, guard=self.interlock)

                if self.exchange_mode == 'flyby':
                    await timed('nav_machine', self.navigate(MACHINE, flyby_entry_pose(MACHINE)))
                    await self.finish_pending_exchange(MACHINE.name)
                    if self.cycle > 1:
                        self.plant.calibrate(self.plant.at('machine'), self.wait.now)
                    await wait_plant(lambda: self.plant.at('machine', SPENT), 'Machine cartridge spent')
                    await timed('flyby_machine',
                                self.flyby_exchange(MACHINE, 'READY_FOR_SWAP', 'SWAP_COMPLETED'))

                    await timed('nav_charger', self.navigate(CHARGER, flyby_entry_pose(CHARGER)))
                    await self.finish_pending_exchange(CHARGER.name)
                    for key in CHARGER.seats:
                        self.plant.calibrate(self.plant.at(key) if self.cycle > 1 else None, self.wait.now)
                    await wait_plant(lambda: any(self.plant.at(key, CHARGED) for key in CHARGER.seats),
                                     'Charged cartridge ready')
                    await timed('flyby_charger',
                                self.flyby_exchange(CHARGER, 'READY_FOR_RECHARGE', 'RECHARGE_COMPLETED'))
                    if self.cycles and self.cycle >= self.cycles:
                        for name in list(self.pending_exchanges):
                            await self.finish_pending_exchange(name)
                    self.event('CYCLE_COMPLETED',
                               f'{time.monotonic() - cycle_wall:.2f} real s / {self.wait.now - cycle_sim:.2f} sim s')
                    if self.cycles and self.cycle >= self.cycles:
                        self.event('TRIAL_COMPLETED',
                                   f'{time.monotonic() - trial_wall:.2f} real s / {self.wait.now:.2f} sim s')
                        return 0
                else:
                    await timed('nav_machine', self.navigate(MACHINE))
                    await timed('dock_machine', self.dock(MACHINE))
                    if self.cycle > 1:
                        self.plant.calibrate(self.plant.at('machine'), self.wait.now)
                    await wait_plant(lambda: self.plant.at('machine', SPENT), 'Machine cartridge spent')
                    await timed('swap_machine', self.exchange(MACHINE, 'READY_FOR_SWAP', 'SWAP_COMPLETED'))
                    await timed('undock_machine', self.leave(0.85))

                    await timed('nav_charger', self.navigate(CHARGER))
                    await timed('dock_charger', self.dock(CHARGER))
                    for key in CHARGER.seats:
                        self.plant.calibrate(self.plant.at(key) if self.cycle > 1 else None, self.wait.now)
                    await wait_plant(lambda: any(self.plant.at(key, CHARGED) for key in CHARGER.seats),
                                     'Charged cartridge ready')
                    await timed('recharge_charger', self.exchange(CHARGER, 'READY_FOR_RECHARGE', 'RECHARGE_COMPLETED'))
                    self.event('CYCLE_COMPLETED',
                               f'{time.monotonic() - cycle_wall:.2f} real s / {self.wait.now - cycle_sim:.2f} sim s')
                    if self.cycles and self.cycle >= self.cycles:
                        self.event('TRIAL_COMPLETED',
                                   f'{time.monotonic() - trial_wall:.2f} real s / {self.wait.now:.2f} sim s')
                        return 0
                    await timed('undock_charger', self.leave(0.35))
            return 0
        except (RuntimeError, TransformException, ValueError) as error:
            if not rclpy.ok(context=self.context):
                return 0
            self.event('FAULT', str(error))
            self.get_logger().error(str(error))
            return 1
        finally:
            if rclpy.ok(context=self.context):
                self.lock()
                self.vision.publish(Bool(data=False))


def main():
    rclpy.init()
    node = IndustrialCycle()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    job = executor.create_task(node.run)
    result = 0
    try:
        executor.spin_until_future_complete(job)
        if job.done():
            result = job.result()
        if result and rclpy.ok():
            if node.plant.fault is None:
                node.get_logger().info('Cycle halted. Cartridge timers remain active while Gazebo runs.')
            executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.plant.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
