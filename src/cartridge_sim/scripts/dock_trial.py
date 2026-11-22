#!/usr/bin/env python3
"""Run a docking trial from the workshop's default spawn."""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

from visual_dock import VisualDock
from navigation_wait import NavigationWait


class DockTrial(VisualDock):
    def __init__(self):
        super().__init__()
        self.vision_enable = self.create_publisher(Bool, '/carrier/dock/vision_enabled',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.set_dock_vision(False)
        self.active = False
        self.drop_until = None
        self.recovered = False
        self.hold_exchange = self.declare_parameter('hold_exchange', False).value
        self.inject_loss = self.declare_parameter('inject_loss', True).value
        self.navigation_timeout_sim = self.declare_parameter('navigation_timeout_sim', 120.0).value
        self.navigation_clock_stall_wall = self.declare_parameter('navigation_clock_stall_wall', 20.0).value
        self.navigation_timeout_wall = self.declare_parameter('navigation_timeout_wall', 900.0).value
        self.navigation_remaining = None

    def set_dock_vision(self, enabled):
        self.vision_enable.publish(Bool(data=enabled))
        self.get_logger().info('Dock camera processing ' + ('ON' if enabled else 'OFF'))

    def hold_for_exchange(self):
        publisher = self.create_publisher(PoseStamped, '/carrier/exchange/ready_pose', 1)
        buffer = Buffer()
        listener = TransformListener(buffer, self)
        odom = None

        def on_odom(msg):
            nonlocal odom
            odom = msg

        self.create_subscription(Odometry, '/carrier/odom', on_odom, qos_profile_sensor_data)
        self.active = False
        stopped_since = None
        anchor = None
        exchange_ready = False
        deadline = time.monotonic() + 45.0

        def yaw(q):
            return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y**2 + q.z**2))

        def wrap(angle):
            return math.atan2(math.sin(angle), math.cos(angle))

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            now = self.get_clock().now()
            command = Twist()
            if not exchange_ready and time.monotonic() >= deadline:
                self.command.publish(command)
                raise RuntimeError('Carrier final approach timed out')
            if odom is None or not 0 <= (now - Time.from_msg(odom.header.stamp)).nanoseconds <= 350_000_000:
                stopped_since = None
                self.command.publish(command)
                continue

            if anchor is None:
                try:
                    carrier = buffer.lookup_transform('iiwa_link_0', 'carrier_dock_estimate', Time())
                    at_image = buffer.lookup_transform(
                        odom.header.frame_id, odom.child_frame_id, Time.from_msg(carrier.header.stamp))
                except TransformException:
                    self.command.publish(command)
                    continue
                if not 0 <= (now - Time.from_msg(carrier.header.stamp)).nanoseconds <= 350_000_000:
                    self.command.publish(command)
                    continue
                anchor = (carrier.transform.translation, yaw(carrier.transform.rotation),
                          at_image.transform.translation, yaw(at_image.transform.rotation))
                self.get_logger().info('Visual docking pose captured; starting straight final approach')
                self.set_dock_vision(False)

            reference, arm_yaw, odom_origin, odom_yaw = anchor
            current = odom.pose.pose
            dx = current.position.x - odom_origin.x
            dy = current.position.y - odom_origin.y
            c, s = math.cos(arm_yaw - odom_yaw), math.sin(arm_yaw - odom_yaw)
            base_x = reference.x + c * dx - s * dy
            base_y = reference.y + s * dx + c * dy
            heading = wrap(arm_yaw + yaw(current.orientation) - odom_yaw)
            yaw_error = wrap(-heading)
            distance = -0.80 - base_x
            velocity = odom.twist.twist
            if distance < -0.015 or math.hypot(dx, dy) > 0.28:
                self.command.publish(command)
                raise RuntimeError('Carrier exceeded the final approach bounds')
            if distance > 0.006 or abs(yaw_error) > math.radians(1.0):
                stopped_since = None
                if not exchange_ready:
                    command.angular.z = max(-0.13, min(0.13, 1.4 * yaw_error)) * self.motion_speed_scale
                    if abs(yaw_error) <= math.radians(2.0):
                        command.linear.x = max(0.0, min(0.05, 0.8 * distance)) * self.motion_speed_scale
                self.command.publish(command)
                continue
            self.command.publish(command)
            if abs(velocity.linear.x) > 0.01 or abs(velocity.angular.z) > 0.02:
                stopped_since = None
                continue
            if stopped_since is None:
                stopped_since = now
            if (now - stopped_since).nanoseconds < 400_000_000:
                continue

            # Use the front part of the existing bed. The cartridge's 130 mm
            # half-length leaves 46 mm to the inside face of the front stop.
            forward, left = 0.09, 0.22535
            pose = PoseStamped()
            pose.header.stamp = odom.header.stamp
            pose.header.frame_id = 'iiwa_link_0'
            pose.pose.position.x = base_x + forward * math.cos(heading) - left * math.sin(heading)
            pose.pose.position.y = base_y + forward * math.sin(heading) + left * math.cos(heading)
            pose.pose.position.z = reference.z + 0.61
            pose.pose.orientation.z = math.sin((heading - math.pi / 2.0) / 2.0)
            pose.pose.orientation.w = math.cos((heading - math.pi / 2.0) / 2.0)
            if not exchange_ready:
                self.get_logger().info('Carrier final approach complete; publishing return placement pose')
                exchange_ready = True
            publisher.publish(pose)

    def on_goal(self, msg):
        if not self.active:
            return
        if self.drop_until is None and self.inject_loss and self.goal is not None:
            if 0.75 < self.goal[0] < 1.10:
                self.drop_until = time.monotonic() + 1.4
                self.get_logger().info('Dropping visual targets for 1.4 s')
        if self.drop_until is None or time.monotonic() >= self.drop_until:
            super().on_goal(msg)

    def navigate(self):
        initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        state = self.create_client(GetState, '/bt_navigator/get_state')
        action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        deadline = time.monotonic() + 60
        while rclpy.ok() and time.monotonic() < deadline:
            if (self.get_clock().now().nanoseconds > 0
                    and initial.get_subscription_count() and state.wait_for_service(0.5)):
                pose = PoseWithCovarianceStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.pose.orientation.w = 1.0
                for index, variance in ((0, 0.04), (7, 0.04), (35, 0.03)):
                    pose.pose.covariance[index] = variance
                initial.publish(pose)
                status = state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, status, timeout_sec=1.0)
                if (status.done() and status.result().current_state.label == 'active'
                        and action.wait_for_server(0.5)):
                    break
            rclpy.spin_once(self, timeout_sec=0.5)
        else:
            raise RuntimeError('Nav2 did not become active')

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = 4.6
        goal.pose.pose.orientation.w = 1.0
        def on_feedback(message):
            distance = message.feedback.distance_remaining
            if math.isfinite(distance):
                self.navigation_remaining = distance

        request = action.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self, request, timeout_sec=10.0)
        if not request.done() or not request.result().accepted:
            raise RuntimeError('Nav2 goal was not accepted')
        handle = request.result()
        result = handle.get_result_async()
        try:
            wait = NavigationWait(self.get_clock().now().nanoseconds / 1e9, time.monotonic(),
                                  self.navigation_timeout_sim, self.navigation_clock_stall_wall,
                                  self.navigation_timeout_wall)
            last_report = time.monotonic()
            while rclpy.ok() and not result.done():
                rclpy.spin_once(self, timeout_sec=0.1)
                if result.done():
                    break
                wall_now = time.monotonic()
                sim_elapsed, wall_elapsed = wait.check(
                    self.get_clock().now().nanoseconds / 1e9, wall_now)
                if wall_now - last_report >= 10.0:
                    remaining = ('awaiting feedback' if self.navigation_remaining is None else
                                 f'{self.navigation_remaining:.3f} m remaining')
                    self.get_logger().info(
                        f'Nav2 approach: {sim_elapsed:.1f} sim s / {wall_elapsed:.1f} wall s; {remaining}')
                    last_report = wall_now
            if not result.done():
                raise RuntimeError('Nav2 approach interrupted')
            sim_elapsed = self.get_clock().now().nanoseconds / 1e9 - wait.sim_start
            if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'Nav2 approach ended with action status {result.result().status} '
                                   f'after {sim_elapsed:.1f} sim s (4=success, 5=canceled, 6=aborted)')
        finally:
            if not result.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel, timeout_sec=2.0)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DockTrial()
    try:
        node.navigate()
        node.get_logger().info('Nav2 succeeded; starting visual docking')
        node.set_dock_vision(True)
        node.started = time.monotonic()
        node.sim_started = None
        node.active = True
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            was_paused = node.paused_at is not None
            node.step()
            if was_paused and node.paused_at is None and node.drop_until is not None:
                node.recovered |= time.monotonic() >= node.drop_until
        if not node.success:
            raise RuntimeError(node.result or 'Docking interrupted')
        if node.inject_loss and not node.recovered:
            raise RuntimeError('Docking succeeded, but injected recovery was not observed')
        node.get_logger().info('Dock trial PASS: ' + node.result)
        if node.hold_exchange:
            node.hold_for_exchange()
        else:
            node.set_dock_vision(False)
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(f'Dock trial incomplete: {error}')
        return 1
    finally:
        node.set_dock_vision(False)
        if node.active and rclpy.ok():
            for _ in range(3):
                node.command.publish(Twist())
                time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
