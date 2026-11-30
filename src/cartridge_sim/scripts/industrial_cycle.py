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
from cartridge_cycle.geometry import footprint, measured_carrier_seat, on_seat, yaw_of
from cartridge_cycle.layout import (CARRIER_START, CARTRIDGE_MODELS, CHARGED, CHARGER,
                                    DOCK_FINAL_ADVANCE, MACHINE, SPENT, STATIONS,
                                    rotate_xy, wrap)
from cartridge_cycle.plant import Plant
from cartridge_cycle.runtime import PoseFeedback, Stable, Wait, latest_message, odometry_stopped
from docking_timing import target_stale
from visual_dock import VisualDock, align_heading, steering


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
        self.feedback = PoseFeedback(self)
        self.plant = Plant(self, self.feedback)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cycles = self.declare_parameter('max_cycles', 0).value
        if self.cycles < 0:
            raise ValueError('max_cycles must be >= 0')
        self.cycle = 0
        self.mode = 'locked'
        self.odom_samples = deque(maxlen=12)
        self.nav_command = None
        self.active_goal = None
        self.nav_timeout = self.declare_parameter('navigation_timeout_sim', 120.0).value
        if not math.isfinite(self.nav_timeout) or self.nav_timeout <= 0:
            raise ValueError('navigation_timeout_sim must be positive')
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.nav_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.initialpose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.exchanges = {name: ActionClient(self, ExchangeCartridges, f'/{station.namespace}/exchange')
                          for name, station in STATIONS.items()}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, '/cycle/state', latched)
        self.vision = self.create_publisher(Bool, '/carrier/dock/vision_enabled', latched)
        self.vision.publish(Bool(data=False))
        self.create_subscription(Twist, '/cmd_vel', self.on_nav_command, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/carrier/odom', self.on_odom, qos_profile_sensor_data)
        # A single output owns the carrier. Nav2 cannot move it while a KUKA is working.
        self.create_timer(0.05, self.command_gate, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_nav_command(self, command):
        if self.mode == 'navigation':
            self.nav_command = command, self.wait.now, time.monotonic()

    def on_odom(self, message):
        self.odom_samples.append(message)

    @property
    def odom(self):
        return latest_message(self, self.odom_samples, 0.35)

    def on_goal(self, message):
        if self.mode == 'vision':
            super().on_goal(message)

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

    def stopped(self):
        return odometry_stopped(self.odom)

    async def stop_confirmed(self):
        stable = Stable(0.35)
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
        await self.wait.until(lambda: all(c.server_is_ready() for c in self.exchanges.values()),
                              'Station action servers', sim=120, wall=180)
        diagnosis = ''

        def inventory_ready():
            nonlocal diagnosis
            observations = {name: self.feedback.get(name) for name in (*CARTRIDGE_MODELS, 'carrier')}
            missing = [name for name, body in observations.items() if body is None]
            if missing:
                diagnosis = 'Missing fresh Gazebo poses for ' + ', '.join(missing)
                return False
            seats = {'machine': MACHINE.seats['machine'],
                     'bay_a': measured_carrier_seat(observations['carrier'], 'bay_a'),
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

    async def navigate(self, station):
        self.event('NAVIGATING', station.name)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, heading = self.world_pose_in_map(station.approach)
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
        self.mode = 'navigation'
        try:
            await self.action(self.nav, goal, f'Nav2 to {station.name}',
                              self.nav_timeout, self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def dock(self, station):
        self.event('DOCKING', station.name)
        self.reset_tracking()
        self.mode = 'vision'
        self.vision.publish(Bool(data=True))
        charger = station.name == CHARGER.name
        try:
            standoff = (await self.locate_charger(station) if charger
                        else await self.visual_standoff(station))
        finally:
            self.lock()
            self.vision.publish(Bool(data=False))
        if charger:
            await self.approach_charger(standoff)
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

    async def locate_charger(self, station):
        # The station heading defines the docking axis. The camera measures the
        # rib centre along that axis independently of noisy visual yaw estimates.
        def world_to_odom():
            try:
                return self.buffer.lookup_transform('odom', 'world', Time()).transform
            except TransformException:
                return None

        transform = await self.wait.until(world_to_odom, 'Charger heading in odometry',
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
            if math.hypot(px - expected_x, py - expected_y) > 0.27:
                return None
            samples.append((used, px, py))
            matching = [(sx, sy) for stamp, sx, sy in samples if used - stamp <= 4_000_000_000
                        and math.hypot(px - sx, py - sy) <= 0.045]
            if len(matching) < 3:
                return None
            centers_x, centers_y = zip(*matching)
            self.get_logger().info(f'Charger reference locked in odometry from {len(matching)} visual frames')
            return median(centers_x) - offset_x, median(centers_y) - offset_y, heading

        return await self.wait.until(measure, 'Charger visual reference while facing the pedestal',
                                     sim=12, wall=90, guard=self.interlock)

    async def approach_charger(self, standoff):
        self.mode = 'local'
        aligning = False
        x, y, heading = standoff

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
            if not -0.08 <= forward <= 0.76 or abs(side) > 0.28:
                raise RuntimeError('Carrier exceeded the charger approach envelope')
            front, left = rotate_xy(dx, dy, -yaw)
            velocity, aligning, result = steering(front, left, wrap(heading - yaw), aligning)
            if velocity is None:
                raise RuntimeError(result)
            command.linear.x, command.angular.z = velocity
            self.command.publish(command)
            return result is not None

        try:
            await self.wait.until(approach, 'Charger odometry approach to the docking axis',
                                  sim=20, wall=130, guard=self.interlock)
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
            if (distance < -0.017 or abs(side) > 0.075
                    or math.hypot(pose.position.x-initial.x, pose.position.y-initial.y) > 0.30):
                raise RuntimeError('Carrier exceeded the final docking envelope')
            if distance <= 0.006 and abs(error) < math.radians(1):
                return True
            twist = Twist()
            # Do not accelerate the last contact-sensitive approach with the arm multiplier.
            twist.angular.z = max(-0.16, min(0.16, 1.4*error))
            if abs(error) < math.radians(3):
                twist.linear.x = max(0.0, min(0.075, 1.05*distance))
            self.command.publish(twist)
            return False
        try:
            await self.wait.until(advance, 'Odometry final approach', sim=14, wall=100,
                                  guard=self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def leave(self):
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
            if abs(side) > 0.045 or abs(angle) > 0.16 or distance < -0.38:
                raise RuntimeError('Carrier exceeded odometry withdrawal bounds')
            if distance <= -0.30:
                return True
            command = Twist()
            command.linear.x = -min(0.09, max(0.035, 0.7*(0.3+distance)))
            command.angular.z = max(-0.12, min(0.12, 1.0*angle))
            self.command.publish(command)
            return False

        try:
            await self.wait.until(retreat, 'Back away from pedestal', sim=12, wall=80,
                                  guard=self.interlock)
        finally:
            self.lock()
        await self.stop_confirmed()

    async def exchange(self, station, ready, completed):
        self.event(ready, station.name)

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

    async def run(self):
        try:
            self.event('INITIALIZING')
            self.get_logger().info(f'Running {self.cycles} complete cycles' if self.cycles
                                   else 'Continuous operation enabled (max_cycles=0)')
            await self.ready()
            while rclpy.ok(context=self.context):
                self.cycle += 1
                await self.navigate(MACHINE)
                await self.dock(MACHINE)
                if self.cycle > 1:
                    self.plant.calibrate(self.plant.at('machine'), self.wait.now)
                await self.wait.until(lambda: self.plant.at('machine', SPENT),
                                      'Machine cartridge spent', sim=920, wall=3600, guard=self.interlock)
                await self.exchange(MACHINE, 'READY_FOR_SWAP', 'SWAP_COMPLETED')
                await self.leave()

                await self.navigate(CHARGER)
                await self.dock(CHARGER)
                for key in CHARGER.seats:
                    self.plant.calibrate(self.plant.at(key) if self.cycle > 1 else None, self.wait.now)
                await self.wait.until(lambda: any(self.plant.at(key, CHARGED) for key in CHARGER.seats),
                                      'Charged cartridge ready', sim=920, wall=3600, guard=self.interlock)
                await self.exchange(CHARGER, 'READY_FOR_RECHARGE', 'RECHARGE_COMPLETED')
                self.event('CYCLE_COMPLETED')
                if self.cycles and self.cycle >= self.cycles:
                    self.event('TRIAL_COMPLETED')
                    return 0
                await self.leave()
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
