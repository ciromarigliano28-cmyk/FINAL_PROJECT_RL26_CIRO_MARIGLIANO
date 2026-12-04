"""Fresh pose feedback and deadline-bounded ROS waits for the cycle."""

from collections import deque
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformException

from cartridge_cycle.geometry import Body, stamp_ns
from cartridge_cycle.layout import CARTRIDGE_MODELS


class Wait:
    def __init__(self, node):
        self.node = node
        self.waiters = []
        self.timer = node.create_timer(0.04, self.notify, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def notify(self):
        if self.waiters:
            pending, self.waiters = self.waiters, []
            for future in pending:
                if not future.done():
                    future.set_result(True)

    async def until(self, predicate, label, sim=25.0, wall=180.0, guard=None):
        start_wall = clock_wall = time.monotonic()
        start_sim = clock_sim = self.now
        while rclpy.ok(context=self.node.context):
            if guard:
                guard()
            result = predicate()
            if result:
                return result
            now, wall_now = self.now, time.monotonic()
            if now < clock_sim:
                raise RuntimeError(f'{label}: simulation clock reset')
            if now > clock_sim:
                if start_sim == 0.0:
                    start_sim = now
                clock_sim, clock_wall = now, wall_now
            if now - start_sim >= sim or wall_now - start_wall >= wall:
                raise RuntimeError(f'{label} timed out after {now-start_sim:.1f} sim s')
            if now > 0 and wall_now - clock_wall >= 20.0:
                raise RuntimeError(f'{label}: simulation clock stalled')
            future = Future()
            self.waiters.append(future)
            await future
        raise RuntimeError(f'{label}: interrupted')

    async def result(self, future, label, sim=25.0, wall=180.0, guard=None):
        future.add_done_callback(lambda _: self.notify())
        await self.until(future.done, label, sim=sim, wall=wall, guard=guard)
        return future.result()


class PoseFeedback:
    def __init__(self, node, on_update=None):
        self.node = node
        self.on_update = on_update
        self.samples = {name: deque(maxlen=40) for name in (*CARTRIDGE_MODELS, 'carrier')}
        for name in self.samples:
            node.create_subscription(TFMessage, f'/cycle/poses/{name}',
                                     lambda msg, key=name: self.receive(key, msg),
                                     qos_profile_sensor_data)

    def receive(self, name, message):
        updated = False
        for transform in message.transforms:
            if transform.child_frame_id.split('::')[-1].split('/')[-1] != name:
                continue
            try:
                self.samples[name].append(Body.from_transform(transform))
                updated = True
            except ValueError:
                pass
        if updated and self.on_update is not None:
            self.on_update()

    def fresh(self, stamp, max_age=0.38):
        return 0 <= self.node.get_clock().now().nanoseconds - stamp <= max_age * 1e9

    def get(self, name):
        return max((body for body in self.samples[name] if self.fresh(body.stamp)),
                   key=lambda body: body.stamp, default=None)

    def nearest(self, name, stamp, max_diff=0.25):
        best = min(self.samples[name], key=lambda body: abs(body.stamp - stamp), default=None)
        if best is None or abs(best.stamp - stamp) > max_diff * 1e9:
            return None
        return best

    def pair(self, name, buffer, tcp_frame, min_stamp=0, max_age=0.38):
        for body in sorted(self.samples[name], key=lambda pose: pose.stamp, reverse=True):
            if body.stamp < min_stamp or not self.fresh(body.stamp, max_age):
                continue
            try:
                stamp = Time(nanoseconds=body.stamp, clock_type=ClockType.ROS_TIME)
                tcp = buffer.lookup_transform('world', tcp_frame, stamp)
                return body, Body.from_transform(tcp)
            except TransformException:
                continue
        return None


class Stable:
    """A measured dwell time based on increasing simulation sample timestamps."""
    def __init__(self, seconds):
        self.duration = seconds * 1e9
        self.reference = None
        self.start = None

    def update(self, sample, stamp, consistent):
        if sample is None:
            self.reference = None
            return False
        if self.reference is None or stamp < self.start or not consistent(sample, self.reference):
            self.reference, self.start = sample, stamp
        return stamp - self.start >= self.duration


def odometry_stopped(odom):
    return (odom is not None and abs(odom.twist.twist.linear.x) < 0.010
            and abs(odom.twist.twist.angular.z) < 0.025)


def latest_message(node, samples, max_age):
    """Keep a recent sample when a newer message arrives ahead of /clock."""
    now = node.get_clock().now().nanoseconds
    return max((msg for msg in samples if 0 <= now - stamp_ns(msg.header.stamp) <= max_age * 1e9),
               key=lambda msg: stamp_ns(msg.header.stamp), default=None)
