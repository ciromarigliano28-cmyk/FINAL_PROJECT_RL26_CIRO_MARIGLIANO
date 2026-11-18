#!/usr/bin/env python3
"""Run one low-speed visual docking attempt after the Nav2 goal finishes."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data


def steering(x, y, yaw, aligning):
    distance = math.hypot(x, y)
    if aligning and distance > 0.07:
        aligning = False
    aligning = aligning or distance <= 0.07
    if aligning:
        if distance <= 0.07 and abs(yaw) <= math.radians(4):
            return (0.0, 0.0), aligning, 'Docking reached visual tolerances'
        return (0.0, max(-0.18, min(0.18, yaw))), aligning, None
    bearing = math.atan2(y, x)
    if abs(bearing) > math.radians(65):
        return None, aligning, 'Exchange goal is outside the forward approach sector'
    speed = min(0.12, 0.55 * distance) if abs(bearing) < math.radians(30) else 0.0
    return (speed, max(-0.25, min(0.25, 1.4 * bearing))), aligning, None


class VisualDock(Node):
    def __init__(self):
        super().__init__('visual_dock')
        self.command = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(PoseStamped, '/carrier/dock/exchange_goal',
                                 self.on_goal, qos_profile_sensor_data)
        self.started = time.monotonic()
        self.sim_started = None
        self.last_received = None
        self.stamp = None
        self.goal = None
        self.aligning = False
        self.paused_at = None
        self.recovery_frames = 0
        self.recovery_turn = 0.0
        self.standoff = self.declare_parameter('dock_standoff', 0.66).value
        self.result = None
        self.success = False
        self.settle_until = None
        self.confirmed_stamp = None
        self.confirmed_frames = 0

    def on_goal(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if msg.header.frame_id != 'base_link' or not 0 <= age <= 0.35:
            return
        if self.stamp is not None and stamp <= self.stamp:
            return
        pose = msg.pose
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        goal = (pose.position.x, pose.position.y, yaw)
        if all(map(math.isfinite, goal)):
            self.goal = goal
            self.stamp = stamp
            self.last_received = time.monotonic()
            if self.paused_at is not None:
                self.recovery_frames += 1

    def step(self):
        now = time.monotonic()
        sim_now = self.get_clock().now().nanoseconds
        if self.sim_started is None and sim_now > 0:
            self.sim_started = sim_now
        sim_elapsed = 0.0 if self.sim_started is None else (sim_now - self.sim_started) / 1e9
        if sim_elapsed > 45.0 or now - self.started > 150.0:
            self.result = f'Docking timed out ({sim_elapsed:.1f} s sim, {now - self.started:.1f} s wall)'
        elif self.last_received is None:
            if now - self.started > 5:
                self.result = 'No fresh visual target'
        else:
            stale = (now - self.last_received > 0.5
                     or not 0 <= self.get_clock().now().nanoseconds - self.stamp <= 500_000_000)
            if stale:
                self.settle_until = None
                self.confirmed_frames = 0
                if self.paused_at is None:
                    self.paused_at = now
                    x, y, yaw = self.goal
                    bearing = math.atan2(y + self.standoff * math.sin(yaw),
                                         x + self.standoff * math.cos(yaw))
                    self.recovery_turn = max(-0.17, min(0.17, bearing))
                    self.get_logger().warning('Visual target stale; stopped, waiting for recovery')
                self.recovery_frames = 0
            if self.paused_at is not None:
                elapsed = now - self.paused_at
                command = Twist()
                # One bounded, in-place search toward the last seen rib plane.
                if stale and 0.25 <= elapsed < 0.25 + abs(self.recovery_turn) / 0.12:
                    command.angular.z = math.copysign(0.12, self.recovery_turn)
                self.command.publish(command)
                if elapsed >= 5.0:
                    self.result = 'Visual target did not recover within 5 s'
                elif not stale and self.recovery_frames >= 3:
                    self.paused_at = None
                    self.get_logger().info('Visual target recovered; resuming docking')
                return
            velocity, self.aligning, result = steering(*self.goal, self.aligning)
            if velocity == (0.0, 0.0) and result:
                self.command.publish(Twist())
                if self.settle_until is None:
                    # Count only images captured after the stop has settled.
                    self.settle_until = self.get_clock().now().nanoseconds + 400_000_000
                    self.confirmed_frames = 0
                if self.stamp > self.settle_until and self.stamp != self.confirmed_stamp:
                    self.confirmed_stamp = self.stamp
                    self.confirmed_frames += 1
                if self.confirmed_frames >= 5:
                    self.result = result
                    self.success = True
                return
            self.settle_until = None
            self.confirmed_frames = 0
            self.result = result
            if velocity is not None:
                linear, angular = velocity
                command = Twist()
                command.linear.x = linear
                command.angular.z = angular
                self.command.publish(command)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VisualDock()
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.05)
            node.step()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for _ in range(3):
                node.command.publish(Twist())
                time.sleep(0.05)
        if node.result:
            logger = node.get_logger()
            (logger.info if node.success else logger.warning)(node.result)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if node.success else 1


if __name__ == '__main__':
    raise SystemExit(main())
