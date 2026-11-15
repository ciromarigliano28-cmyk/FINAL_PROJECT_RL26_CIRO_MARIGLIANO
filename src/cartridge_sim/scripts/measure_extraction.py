#!/usr/bin/env python3
"""Compare the Gazebo cartridge pose with the arm TCP at matching times."""

from collections import deque
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


def vector(point):
    return np.array([point.x, point.y, point.z])


def rotate(value, axis, scalar):
    return value + 2.0 * np.cross(axis, np.cross(axis, value) + scalar * value)


class ExtractionMeasurement(Node):
    def __init__(self):
        super().__init__('measure_extraction')
        self.extraction_distance_mm = self.declare_parameter('extraction_distance_mm', 32.0).value
        self.automatic = self.declare_parameter('automatic', False).value
        self.capture_enabled = not self.automatic
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.samples = deque(maxlen=40)
        self.baseline = None
        self.last_report = None
        self.peak_slip = 0.0
        self.create_subscription(
            TFMessage, '/iiwa/test/spent_filter_pose', self.receive, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.measure)
        self.get_logger().info('Waiting for synchronized cartridge pose and TCP TF')

    def receive(self, message):
        for pose in message.transforms:
            if pose.child_frame_id.split('::')[-1].split('/')[-1] == 'spent_filter':
                self.samples.append(pose)

    def measure(self):
        while self.samples:
            pose = self.samples[0]
            stamp = Time.from_msg(pose.header.stamp)
            try:
                tcp = self.buffer.lookup_transform('world', 'gripper_tcp', stamp)
            except TransformException:
                # Older samples may predate the listener. Retain recent ones for interpolation.
                if len(self.samples) > 8:
                    self.samples.popleft()
                    continue
                return
            self.samples.popleft()
            if not self.capture_enabled:
                continue

            center = vector(pose.transform.translation)
            rotation = pose.transform.rotation
            q = vector(rotation)
            offset = np.array([0.0, -0.295, 0.075])
            handle = center + rotate(offset, q, rotation.w)
            point = vector(tcp.transform.translation)
            relative = rotate(point - handle, -q, rotation.w)
            if self.baseline is None or stamp < self.baseline[0]:
                self.baseline = stamp, center, handle, point, relative
                self.last_report = None
                self.peak_slip = 0.0
                self.get_logger().info('Baseline captured.' if self.automatic else
                                       'Baseline captured. Start test_extraction now.')
            _, center0, handle0, point0, relative0 = self.baseline
            center_delta = 1000.0 * (center - center0)
            handle_delta = 1000.0 * (handle - handle0)
            tcp_delta = 1000.0 * (point - point0)
            slip = 1000.0 * (relative - relative0)
            self.peak_slip = max(self.peak_slip, float(np.linalg.norm(slip)))
            if self.last_report is None or stamp.nanoseconds - self.last_report >= 10**9:
                self.last_report = stamp.nanoseconds
                yaw = math.atan2(
                    2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                    1.0 - 2.0 * (rotation.y**2 + rotation.z**2),
                )
                self.get_logger().info(
                    f'Cartridge origin XYZ={tuple(round(float(x), 4) for x in center)} m, '
                    f'yaw={math.degrees(yaw):+.2f} deg | '
                    f'dY cartridge={center_delta[1]:+.2f}, handle={handle_delta[1]:+.2f}, '
                    f'TCP={tcp_delta[1]:+.2f} mm | '
                    f'relative drift={np.linalg.norm(slip):.2f} mm, peak={self.peak_slip:.2f} mm'
                )


def run_automatic(node):
    from action_msgs.msg import GoalStatus
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ConfigureController, LoadController, SwitchController
    from rclpy.action import ActionClient
    from std_msgs.msg import Float64MultiArray
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectoryPoint

    def wait_until(predicate, description, timeout=30.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out waiting for {description}')
            rclpy.spin_once(node, timeout_sec=0.1)

    def result(future, description):
        wait_until(future.done, description)
        return future.result()

    def request(client, message, description):
        wait_until(client.service_is_ready, description)
        return result(client.call_async(message), description)

    def manager_request(service, endpoint, message, description):
        client = node.create_client(service, '/iiwa/controller_manager/' + endpoint)
        if not request(client, message, description).ok:
            raise RuntimeError(f'{description} failed')

    def simulation_wait(seconds):
        start = node.get_clock().now()
        wait_until(lambda: (node.get_clock().now() - start).nanoseconds >= seconds * 1e9,
                   f'{seconds} simulated seconds')

    status = node.create_client(Trigger, '/iiwa/machine_approach_status')
    deadline = time.monotonic() + 120
    while not request(status, Trigger.Request(), 'approach status').success:
        if time.monotonic() >= deadline:
            raise RuntimeError('Machine approach did not complete')
        simulation_wait(0.5)

    action = ActionClient(node, FollowJointTrajectory,
                          '/iiwa/gripper_controller/follow_joint_trajectory')
    wait_until(action.server_is_ready, 'gripper action')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ['iiwa_upper_finger_joint', 'iiwa_lower_finger_joint']
    point = JointTrajectoryPoint(positions=[0.010, 0.006])
    point.time_from_start.sec = 2
    goal.trajectory.points = [point]
    handle = result(action.send_goal_async(goal), 'gripper goal acceptance')
    if not handle.accepted:
        raise RuntimeError('Gripper goal rejected')
    outcome = result(handle.get_result_async(), 'gripper closure')
    if outcome.status != GoalStatus.STATUS_SUCCEEDED or outcome.result.error_code != 0:
        raise RuntimeError(f'Gripper closure failed: {outcome.result.error_string}')

    name = 'gripper_force_controller'
    manager_request(LoadController, 'load_controller', LoadController.Request(name=name),
                    'load gripper force controller')
    manager_request(ConfigureController, 'configure_controller',
                    ConfigureController.Request(name=name), 'configure gripper force controller')
    switch = SwitchController.Request()
    switch.deactivate_controllers = ['gripper_controller']
    switch.activate_controllers = [name]
    switch.strictness = SwitchController.Request.STRICT
    switch.timeout.sec = 5
    manager_request(SwitchController, 'switch_controller', switch, 'switch to force control')
    force = node.create_publisher(Float64MultiArray, '/iiwa/gripper_force_controller/commands', 1)
    wait_until(lambda: force.get_subscription_count() > 0, 'gripper force subscriber')
    for values in ([0.40, 0.60], [0.90, 1.10]):
        force.publish(Float64MultiArray(data=values))
        node.get_logger().info(f'Gripper force command: {values} N')
        simulation_wait(2.0)

    node.samples.clear()
    node.capture_enabled = True
    wait_until(lambda: node.baseline is not None, 'synchronized measurement baseline')
    extraction = node.create_client(Trigger, '/iiwa/test_extraction')
    response = request(extraction, Trigger.Request(), 'extraction')
    if not response.success:
        raise RuntimeError(response.message)
    node.get_logger().info(response.message)
    simulation_wait(4.0 + 5.0 * max(1.0, node.extraction_distance_mm / 80.0))
    node.get_logger().info('Extraction trial finished; see synchronized measurements above.')


def main():
    rclpy.init()
    node = ExtractionMeasurement()
    try:
        if node.automatic:
            run_automatic(node)
        else:
            rclpy.spin(node)
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
