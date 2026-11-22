#!/usr/bin/env python3
"""Compare the Gazebo cartridge pose with the arm TCP at matching times."""

from collections import deque
import math
import time

import numpy as np
import rclpy
from descent_profile import descent_velocity
from navigation_wait import NavigationWait
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener


RELEASE_FINGER_POSITION = -0.016


BASE_CORNERS = np.array([[x, y, 0.0] for x in (-0.18, 0.18) for y in (-0.13, 0.13)])


def vector(point):
    return np.array([point.x, point.y, point.z])


def rotate(value, axis, scalar):
    return value + 2.0 * np.cross(axis, np.cross(axis, value) + scalar * value)


class ExtractionMeasurement(Node):
    def __init__(self):
        super().__init__('measure_extraction')
        self.extraction_distance_mm = self.declare_parameter('extraction_distance_mm', 32.0).value
        self.automatic = self.declare_parameter('automatic', False).value
        self.wait_for_dock = self.declare_parameter('wait_for_dock', False).value
        self.continuous_descent = self.declare_parameter('continuous_descent', True).value
        self.payload_compensation = self.declare_parameter('payload_compensation', False).value
        self.pickup_lift = self.declare_parameter('pickup_lift', False).value
        self.lift_samples = deque(maxlen=100)
        self.capture_enabled = not self.automatic
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.samples = deque(maxlen=40)
        self.carrier_truth = deque(maxlen=40)
        self.cartridge_truth = None
        if self.wait_for_dock:
            self.create_subscription(
                TFMessage, '/carrier/dock/ground_truth', self.receive_carrier,
                qos_profile_sensor_data)
        self.baseline = None
        self.last_report = None
        self.peak_slip = 0.0
        self.create_subscription(
            TFMessage, '/iiwa/test/spent_filter_pose', self.receive, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.measure)
        self.get_logger().info('Waiting for synchronized cartridge pose and TCP TF')

    def receive_carrier(self, message):
        if len(message.transforms) == 1:
            self.carrier_truth.append(message.transforms[0])

    def report_hover(self, label="Hover", *, include_floor=False, correction=False, log=True):
        cartridge = self.cartridge_truth
        if cartridge is None or not self.carrier_truth:
            raise RuntimeError('Hover diagnostics unavailable: missing Gazebo pose')
        stamp = Time.from_msg(cartridge.header.stamp)
        carrier = min(self.carrier_truth, key=lambda pose: abs(
            (Time.from_msg(pose.header.stamp) - stamp).nanoseconds))
        if (not 0 <= (self.get_clock().now() - stamp).nanoseconds <= 350_000_000 or
                abs((Time.from_msg(carrier.header.stamp) - stamp).nanoseconds) > 100_000_000):
            raise RuntimeError('Hover diagnostics unavailable: stale Gazebo pose')
        payload = cartridge.transform
        base = carrier.transform
        def into_carrier(vectors):
            world = rotate(vectors, vector(payload.rotation), payload.rotation.w)
            return rotate(world, -vector(base.rotation), base.rotation.w)

        origin = rotate(vector(payload.translation) - vector(base.translation),
                        -vector(base.rotation), base.rotation.w)
        local = BASE_CORNERS.copy()
        base_heights = (origin + into_carrier(local))[:, 2]
        low_z, high_z = float(min(base_heights)), float(max(base_heights))

        # The front plate extends to -0.1355 m. Include its overhang and the
        # projection of the tilted shell within reach of the 40 mm bay lips.
        local[local[:, 1] < 0.0, 1] = -0.1355
        bottom = origin + into_carrier(local)
        up = into_carrier(np.array([0.0, 0.0, 1.0]))
        shell_height = min(0.124, 0.043 / up[2]) if up[2] > 0.0 else 0.124
        outline = np.vstack((bottom, bottom + shell_height * up))
        lower, upper = outline.min(axis=0), outline.max(axis=0)
        margins = 1000.0 * np.array([
            lower[0] + 0.29, 0.266 - upper[0],
            lower[1] - 0.0525, 0.4275 - upper[1],
        ])
        if log:
            self.get_logger().info(
                f'{label} footprint (Gazebo) | rear={margins[0]:+.1f}, front={margins[1]:+.1f}, '
                f'right={margins[2]:+.1f}, left={margins[3]:+.1f} mm | '
                f'clearance above lip={(low_z - 0.65) * 1000.0:+.1f} mm')
        if correction:
            # Gazebo feedback for this simulation trial. Positive carrier Y is left.
            # Preserve the reachable front-of-bay target along X unless its
            # measured longitudinal margin requires a bounded correction.
            shift_x = max(0.0, 16.0 - margins[0]) - max(0.0, 16.0 - margins[1])
            shift = np.array([shift_x / 1000.0,
                              (margins[3] - margins[2]) / 2000.0, 0.0])
            shift *= min(1.0, 0.012 / max(float(np.linalg.norm(shift)), 1e-9))
            world_shift = rotate(shift, vector(base.rotation), base.rotation.w)
            try:
                arm = self.buffer.lookup_transform('iiwa_link_0', 'world', stamp)
            except TransformException as error:
                raise RuntimeError('Centering unavailable: missing synchronized arm transform') from error
            arm_shift = rotate(world_shift, vector(arm.transform.rotation),
                               arm.transform.rotation.w)
            return margins, low_z - 0.65, arm_shift, cartridge.header.stamp
        result = float(min(margins)), low_z - 0.65
        if include_floor:
            return (*result, low_z - 0.61, high_z - 0.61)
        return result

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

            self.cartridge_truth = pose
            center = vector(pose.transform.translation)
            rotation = pose.transform.rotation
            q = vector(rotation)
            offset = np.array([0.0, -0.006658, 0.180])
            handle = center + rotate(offset, q, rotation.w)
            point = vector(tcp.transform.translation)
            relative = rotate(point - handle, -q, rotation.w)
            if self.pickup_lift:
                corners = ((x, y, 0.0) for x in (-0.18, 0.18) for y in (-0.13, 0.13))
                lowest_z = min((center + rotate(np.array(c), q, rotation.w))[2] for c in corners)
                self.lift_samples.append((stamp.nanoseconds, float(lowest_z)))
            if self.baseline is None or stamp < self.baseline[0]:
                self.baseline = stamp, center, handle, point, relative
                self.last_report = None
                self.peak_slip = 0.0
                self.get_logger().info('Baseline captured.' if self.automatic else
                                       'Baseline captured. Start the manual arm motion now.')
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
                balance = ''
                if self.pickup_lift:
                    tilt_deg = math.degrees(math.acos(np.clip(
                        1.0 - 2.0 * (rotation.x**2 + rotation.y**2), -1.0, 1.0)))
                    balance = (f' | tilt={tilt_deg:.2f} deg, '
                               f'lowest corner Z={lowest_z:.4f} m')
                self.get_logger().info(
                    f'Cartridge origin XYZ={tuple(round(float(x), 4) for x in center)} m, '
                    f'yaw={math.degrees(yaw):+.2f} deg | '
                    f'dY cartridge={center_delta[1]:+.2f}, handle={handle_delta[1]:+.2f}, '
                    f'TCP={tcp_delta[1]:+.2f} mm | '
                    f'dZ cartridge={center_delta[2]:+.2f}, handle={handle_delta[2]:+.2f}, '
                    f'TCP={tcp_delta[2]:+.2f} mm | '
                    f'relative drift={np.linalg.norm(slip):.2f} mm, peak={self.peak_slip:.2f} mm'
                    f'{balance}'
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
                   f'{seconds} simulated seconds', timeout=max(30.0, 5.0 * seconds))

    def set_payload(state):
        if not node.payload_compensation:
            return
        if state not in ('spent', 'empty'):
            raise RuntimeError('This deposit trial only measures the spent cartridge')
        from cartridge_sim.srv import SetPayload
        message = SetPayload.Request()
        message.state = state
        message.center.header.frame_id = 'iiwa_open_gripper'
        message.center.header.stamp = node.get_clock().now().to_msg()
        if state != 'empty':
            pose = node.cartridge_truth
            if pose is None:
                raise RuntimeError('Payload activation requires synchronized cartridge geometry')
            stamp = Time.from_msg(pose.header.stamp)
            if not 0 <= (node.get_clock().now() - stamp).nanoseconds <= 350_000_000:
                raise RuntimeError('Payload activation refused: stale cartridge pose')
            try:
                tip = node.buffer.lookup_transform('world', 'iiwa_open_gripper', stamp)
            except TransformException as error:
                raise RuntimeError('Payload activation requires synchronized tip TF') from error
            rotation = pose.transform.rotation
            world_com = vector(pose.transform.translation) + rotate(
                np.array([0.0, -0.00665771, 0.04280492]), vector(rotation), rotation.w)
            tip_rotation = tip.transform.rotation
            center = rotate(world_com - vector(tip.transform.translation),
                            -vector(tip_rotation), tip_rotation.w)
            message.center.header.stamp = pose.header.stamp
            message.center.point.x, message.center.point.y, message.center.point.z = map(float, center)
            # workshop.sdf spent_filter/body; spare_filter has a different mass.
            message.mass = 0.14062491
        client = node.create_client(SetPayload, '/iiwa/set_payload')
        try:
            response = request(client, message, 'payload ' + state)
            if not response.success:
                raise RuntimeError(response.message)
            node.get_logger().info(response.message)
        finally:
            node.destroy_client(client)
        simulation_wait(0.6)

    motion_status = node.create_client(Trigger, '/iiwa/placement_motion_status')

    def await_placement_motion(guard=None):
        deadline = time.monotonic() + 150.0
        response = None
        next_report = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            response = request(motion_status, Trigger.Request(), 'placement motion status')
            if guard is not None:
                guard()
            if response.success:
                # The controller already verified a 0.5 s stability window.
                # Acquire a synchronized sample taken after its acknowledgement.
                settled = node.get_clock().now()
                wait_until(lambda: node.cartridge_truth is not None and
                           Time.from_msg(node.cartridge_truth.header.stamp) >= settled,
                           'fresh cartridge measurement at the settled endpoint', timeout=4.0)
                if guard is not None:
                    guard()
                return
            if time.monotonic() >= next_report:
                node.get_logger().info(response.message)
                next_report = time.monotonic() + 10.0
            simulation_wait(0.1)
        details = response.message if response is not None else 'no controller response'
        raise RuntimeError(f'Placement motion did not settle: {details}')

    status = node.create_client(Trigger, '/iiwa/machine_approach_status')
    deadline = time.monotonic() + 120.0
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            raise RuntimeError('Machine approach did not complete')
        if not status.wait_for_service(timeout_sec=min(1.0, remaining)):
            continue
        future = status.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=min(3.0, remaining))
        if not future.done():
            status.remove_pending_request(future)
            continue
        if future.result().success:
            break
        rclpy.spin_once(node, timeout_sec=0.5)

    if node.wait_for_dock:
        from geometry_msgs.msg import PoseStamped

        dock_pose = None

        def receive_dock_pose(msg):
            nonlocal dock_pose
            dock_pose = msg

        def dock_ready():
            return (dock_pose is not None and dock_pose.header.frame_id == 'iiwa_link_0'
                    and 0 <= (node.get_clock().now() - Time.from_msg(
                        dock_pose.header.stamp)).nanoseconds <= 350_000_000)

        node.create_subscription(
            PoseStamped, '/carrier/exchange/ready_pose', receive_dock_pose, 1)
        node.get_logger().info('Waiting for the stopped carrier and fresh return-bay pose')
        # Waiting for a robot mission is measured in simulated time. Short
        # service/transport waits elsewhere retain their real-time deadlines.
        docking_wait = NavigationWait(node.get_clock().now().nanoseconds / 1e9,
                                      time.monotonic(), sim_timeout=120.,
                                      label='Carrier navigation/docking')
        while not dock_ready():
            rclpy.spin_once(node, timeout_sec=0.1)
            if dock_ready():
                break
            docking_wait.check(node.get_clock().now().nanoseconds / 1e9, time.monotonic())
        point = dock_pose.pose.position
        node.get_logger().info(
            f'Carrier ready; return bay in iiwa_link_0: [{point.x:.3f}, {point.y:.3f}, {point.z:.3f}] m')

    action = ActionClient(node, FollowJointTrajectory,
                          '/iiwa/gripper_controller/follow_joint_trajectory')
    wait_until(action.server_is_ready, 'gripper action')
    handling_start = node.get_clock().now()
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
    if not node.pickup_lift:
        return

    # Require a full second of fresh measurements after the motion settles.
    start = node.get_clock().now().nanoseconds
    simulation_wait(1.1)
    end = node.get_clock().now().nanoseconds
    samples = [(t, z) for t, z in node.lift_samples if start <= t <= end]
    if (len(samples) < 5 or samples[0][0] - start > 200_000_000 or
            end - samples[-1][0] > 200_000_000 or
            any(t1 - t0 > 200_000_000 for (t0, _), (t1, _) in zip(samples, samples[1:]))):
        raise RuntimeError('Pickup lift unverified: missing synchronized pose samples')
    clearance_mm = (min(z for _, z in samples) - 0.860) * 1000.0
    if clearance_mm < 3.0:
        raise RuntimeError(f'Pickup lift failed: minimum base clearance {clearance_mm:.2f} mm')
    node.get_logger().info(f'Pickup lift PASS: minimum base clearance {clearance_mm:.2f} mm')
    set_payload('spent')
    if node.wait_for_dock:
        transfer = node.create_client(Trigger, '/iiwa/plan_carrier_place')
        wait_until(transfer.service_is_ready, 'transfer service')
        wait_until(dock_ready, 'fresh return-bay pose before transfer')
        response = result(transfer.call_async(Trigger.Request()), 'transfer')
        if not response.success:
            raise RuntimeError(response.message)
        node.get_logger().info(response.message)
        await_placement_motion()
        correction_pub = node.create_publisher(PoseStamped, '/iiwa/placement_correction', 1)
        correction_status = node.create_client(Trigger, '/iiwa/placement_correction_status')

        def send_correction(command):
            correction_pub.publish(command)
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                response = request(correction_status, Trigger.Request(), 'correction reception')
                if response.success:
                    return
                rclpy.spin_once(node, timeout_sec=0.01)
            raise RuntimeError('Controller did not receive fresh measured correction')

        centering = node.create_client(Trigger, '/iiwa/center_cartridge')
        wait_until(centering.service_is_ready, 'centering service')
        wait_until(lambda: correction_pub.get_subscription_count() > 0,
                   'centering correction subscriber')
        def baseline_centering():
            for attempt in range(5):
                margins, clearance, shift, stamp = node.report_hover(correction=True)
                if (min(margins) >= 2.0 and min(margins[:2]) >= 14.0
                        and abs(margins[3] - margins[2]) <= 1.0):
                    break
                if clearance < 0.005:
                    raise RuntimeError('Centering withheld: hover height insufficient')
                if (margins[0] + margins[1]) / 2.0 < 2.0:
                    raise RuntimeError('Cartridge longitudinal footprint cannot fit with 2 mm margins')
                if (margins[2] + margins[3]) / 2.0 < 2.0:
                    raise RuntimeError('Centering cannot provide 2 mm on both sides at this orientation')
                wait_until(dock_ready, 'fresh carrier pose before centering')
                command = PoseStamped()
                command.header.frame_id = 'iiwa_link_0'
                command.header.stamp = stamp
                command.pose.position.x = float(shift[0])
                command.pose.position.y = float(shift[1])
                command.pose.orientation.w = 1.0
                send_correction(command)
                response = request(centering, Trigger.Request(), 'measured centering')
                if not response.success:
                    raise RuntimeError(response.message)
                node.get_logger().info(
                    f'Centering {attempt + 1}: arm delta '
                    f'[{shift[0] * 1000:+.2f}, {shift[1] * 1000:+.2f}] mm (Gazebo feedback)')
                await_placement_motion()
            margins, clearance, _, _ = node.report_hover(correction=True)
            entry_ready = (min(margins) >= 2.0 and min(margins[:2]) >= 14.0 and clearance >= .005)
            if not entry_ready:
                raise RuntimeError('Descent withheld: requires 14 mm longitudinal, 2 mm lateral '
                                   'and 5 mm clearance above the lips')
        baseline_centering()
        descent = node.create_client(Trigger, '/iiwa/lower_cartridge')
        hold = node.create_client(Trigger, '/iiwa/hold_placement')
        wait_until(descent.service_is_ready, 'descent service')
        wait_until(hold.service_is_ready, 'placement hold service')

        def guard_descent():
            try:
                margin, _, low, _ = node.report_hover(include_floor=True, log=False)
                if not dock_ready() or margin < 2.0 or low < -0.002:
                    raise RuntimeError(
                        f'Descent guard: margin {margin:.2f} mm, floor clearance {low * 1000:.2f} mm, '
                        f'carrier fresh={dock_ready()}')
            except RuntimeError:
                stopped = request(hold, Trigger.Request(), 'hold placement after guard failure')
                node.get_logger().error(stopped.message)
                raise

        _, _, initial_low, _ = node.report_hover('Before descent', include_floor=True)
        descent_start = node.get_clock().now()
        if node.continuous_descent:
            from geometry_msgs.msg import TwistStamped

            stream = node.create_publisher(TwistStamped, '/iiwa/descent_velocity', 1)
            begin = node.create_client(Trigger, '/iiwa/start_continuous_descent')
            stream_status = node.create_client(Trigger, '/iiwa/continuous_descent_status')
            wait_until(begin.service_is_ready, 'continuous descent service')
            wait_until(stream_status.service_is_ready, 'continuous descent status')
            wait_until(lambda: stream.get_subscription_count() > 0, 'descent velocity subscriber')

            def publish_velocity():
                guard_descent()
                margins, _, shift, stamp = node.report_hover(correction=True, log=False)
                _, _, low, high = node.report_hover(include_floor=True, log=False)
                if initial_low - low > 0.080:
                    raise RuntimeError('Continuous descent exceeded 80 mm measured travel')
                if low < 0.003 and high > 0.025:
                    raise RuntimeError('Continuous descent: opposite corner too high near floor')
                command = TwistStamped()
                command.header.frame_id = 'iiwa_link_0'
                # Timestamp of the geometry, not the publication time: stale
                # measurements must never refresh the C++ watchdog.
                command.header.stamp = stamp
                vx, vy, vz = descent_velocity(low, margins, shift)
                command.twist.linear.x = vx
                command.twist.linear.y = vy
                command.twist.linear.z = vz
                stream.publish(command)
                return low, high, min(margins)

            try:
                # Reliable topics and services do not share an arrival order.
                # Retry only before activation, publishing a fresh command first.
                deadline = time.monotonic() + 5.0
                while True:
                    publish_velocity()
                    response = request(begin, Trigger.Request(), 'start continuous descent')
                    if response.success:
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError(response.message)
                    rclpy.spin_once(node, timeout_sec=0.02)
                node.get_logger().info(response.message)
                last_command = last_status = last_report = -1.0
                progress_stamp = node.get_clock().now()
                progress_low = initial_low
                wall_deadline = time.monotonic() + 180.0
                while True:
                    rclpy.spin_once(node, timeout_sec=0.01)
                    elapsed = (node.get_clock().now() - descent_start).nanoseconds / 1e9
                    if elapsed < 0.0 or elapsed > 35.0 or time.monotonic() > wall_deadline:
                        raise RuntimeError('Continuous descent timed out or clock reset')
                    if elapsed - last_command < 0.04:
                        continue
                    low, high, margin = publish_velocity()
                    last_command = elapsed
                    if elapsed - last_status >= 0.15:
                        status = request(stream_status, Trigger.Request(), 'continuous descent watchdog')
                        if not status.success:
                            raise RuntimeError(status.message)
                        last_status = elapsed
                    if low <= 0.004 and high <= 0.025:
                        break
                    if progress_low - low >= 0.0002:
                        progress_low, progress_stamp = low, node.get_clock().now()
                    elif (node.get_clock().now() - progress_stamp).nanoseconds > 3e9:
                        raise RuntimeError('Continuous descent stalled for 3 simulated seconds')
                    if elapsed - last_report >= 1.0:
                        node.get_logger().info(
                            f'Continuous descent: {elapsed:.2f} sim s; floor {low*1000:.2f} mm; '
                            f'minimum margin {margin:.3f} mm')
                        last_report = elapsed
            finally:
                stopped = request(hold, Trigger.Request(), 'stop continuous descent at measured pose')
                node.get_logger().info(stopped.message)
                if not stopped.success:
                    raise RuntimeError('Continuous descent hold rejected')
                node.destroy_publisher(stream)
                node.destroy_client(begin)
                node.destroy_client(stream_status)
            await_placement_motion(guard=guard_descent)
        else:
            requested_travel = 0.0
            for step_number in range(24):
                guard_descent()
                margin_mm, _, low, high = node.report_hover(
                    f'Descent step {step_number}', include_floor=True)
                if low <= 0.004 and high <= 0.025:
                    break
                if initial_low - low > 0.080:
                    raise RuntimeError('Descent exceeded 80 mm measured travel')
                # Approach the floor from measurements, including grasp slip and
                # steady tracking offset. Leave 3 mm for settling after opening.
                distance = min(0.005, max(0.0005, low - 0.003))
                command = PoseStamped()
                command.header.frame_id = 'iiwa_link_0'
                command.header.stamp = node.cartridge_truth.header.stamp
                requested_travel += distance
                if requested_travel > 0.080 or requested_travel - (initial_low - low + distance) > 0.006:
                    raise RuntimeError(
                        f'Descent stopped: commanded {requested_travel * 1000:.1f} mm including next step, '
                        f'measured travel {(initial_low - low) * 1000:.1f} mm before step')
                if low < 0.003 and high > 0.025:
                    raise RuntimeError('Descent stopped: low corner near floor with opposite corner too high')
                command.pose.position.z = -distance
                command.pose.orientation.w = 1.0
                send_correction(command)
                response = request(descent, Trigger.Request(), 'measured vertical descent step')
                if not response.success:
                    raise RuntimeError(response.message)
                node.get_logger().info(
                    f'Descent feedback {step_number + 1}: down {distance * 1000:.2f} mm; '
                    f'measured floor clearance {low * 1000:.2f} mm')
                await_placement_motion(guard=guard_descent)
            else:
                raise RuntimeError('Descent did not converge after 24 measured steps')
        descent_elapsed = (node.get_clock().now() - descent_start).nanoseconds / 1e9
        node.get_logger().info(
            f'Descent completed in {descent_elapsed:.2f} sim s '
            f'({"continuous" if node.continuous_descent else "stepped"})')
        wait_until(dock_ready, 'fresh return-bay pose before release', timeout=3.0)
        margin_mm, _, low, high = node.report_hover('Descent', include_floor=True)
        if not (margin_mm >= 2.0 and -0.002 <= low <= 0.004 and high <= 0.025):
            raise RuntimeError(
                f'Release withheld: minimum margin {margin_mm:.1f} mm; '
                f'base spans [{low * 1000:+.1f}, {high * 1000:+.1f}] mm above the floor')

        # Open under measured effort before handing the unloaded fingers back
        # to the trajectory controller. Each joint retracts past its pickup opening to clear the hooks.
        from sensor_msgs.msg import JointState

        finger_sample = None

        def receive_fingers(message):
            nonlocal finger_sample
            try:
                positions = [message.position[message.name.index(joint)]
                             for joint in goal.trajectory.joint_names]
            except (ValueError, IndexError):
                return
            if all(math.isfinite(q) for q in positions):
                finger_sample = Time.from_msg(message.header.stamp), positions

        node.create_subscription(
            JointState, '/iiwa/joint_state_broadcaster/joint_states',
            receive_fingers, qos_profile_sensor_data)

        def fresh_fingers():
            return (finger_sample is not None and
                    0 <= (node.get_clock().now() - finger_sample[0]).nanoseconds < 250_000_000)

        wait_until(fresh_fingers, 'fresh finger positions before opening')
        start = node.get_clock().now()
        open_since = None
        try:
            while True:
                if not fresh_fingers():
                    raise RuntimeError('Release stopped: stale finger measurements')
                elapsed = (node.get_clock().now() - start).nanoseconds / 1e9
                stamp, positions = finger_sample
                if all(abs(q - RELEASE_FINGER_POSITION) <= 0.001 for q in positions):
                    if open_since is None:
                        open_since = stamp
                    if (stamp - open_since).nanoseconds >= 300_000_000:
                        break
                else:
                    open_since = None
                if elapsed >= 5.0:
                    raise RuntimeError(f'Release stalled: finger positions {positions} m')
                # Independent outward force, tapered near the open stops.
                limit = min(4.0, 0.8 + 1.2 * elapsed)
                forces = [-min(limit, max(0.0, 0.35 + 500.0 * (q - RELEASE_FINGER_POSITION))) for q in positions]
                force.publish(Float64MultiArray(data=forces))
                simulation_wait(0.05)
        finally:
            force.publish(Float64MultiArray(data=[0.0, 0.0]))
        node.get_logger().info(
            f'Fingers open under effort: {positions[0]*1000:.2f}, {positions[1]*1000:.2f} mm')

        # Transfer the finger joints back to the position controller.
        switch = SwitchController.Request()
        switch.deactivate_controllers = [name]
        switch.activate_controllers = ['gripper_controller']
        switch.strictness = SwitchController.Request.STRICT
        switch.timeout.sec = 5
        manager_request(SwitchController, 'switch_controller', switch,
                        'switch gripper to position control for release')

        wait_until(action.server_is_ready, 'gripper action after controller switch')
        open_goal = FollowJointTrajectory.Goal()
        open_goal.trajectory.joint_names = goal.trajectory.joint_names
        open_point = JointTrajectoryPoint(positions=[RELEASE_FINGER_POSITION] * 2)
        open_point.time_from_start.sec = 2
        open_goal.trajectory.points = [open_point]

        open_handle = result(action.send_goal_async(open_goal), 'gripper opening acceptance')
        if not open_handle.accepted:
            raise RuntimeError('Gripper opening goal rejected')
        opened = result(open_handle.get_result_async(), 'gripper opening')
        if (opened.status != GoalStatus.STATUS_SUCCEEDED or
                opened.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            raise RuntimeError(f'Gripper opening failed: {opened.result.error_string}')

        def hook_geometry():
            cartridge = node.cartridge_truth
            stamp = Time.from_msg(cartridge.header.stamp)
            try:
                tcp = node.buffer.lookup_transform('world', 'gripper_tcp', stamp)
                arm = node.buffer.lookup_transform('iiwa_link_0', 'world', stamp)
            except TransformException as error:
                raise RuntimeError('Cannot verify hook clearance without synchronized TCP') from error
            handle_box = np.array([[x, -0.006658 + y, 0.180 + z]
                                   for x in (-0.062, 0.062)
                                   for y in (-0.014, 0.014)
                                   for z in (-0.012, 0.012)])
            payload = cartridge.transform
            world_box = vector(payload.translation) + rotate(
                handle_box, vector(payload.rotation), payload.rotation.w)
            in_gripper = rotate(world_box - vector(tcp.transform.translation),
                                -vector(tcp.transform.rotation), tcp.transform.rotation.w)
            hook_lower = -0.020 + finger_sample[1][0]
            hook_upper = 0.020 - finger_sample[1][1]
            clearance = min(float(in_gripper[:, 1].min()) - hook_lower,
                            hook_upper - float(in_gripper[:, 1].max()))
            # Find the closest lateral shift giving 3 mm on both hook tips.
            shift_low = float(in_gripper[:, 1].max()) - hook_upper + 0.003
            shift_high = float(in_gripper[:, 1].min()) - hook_lower - 0.003
            if shift_low > shift_high:
                raise RuntimeError('Handle projection exceeds the open hook gap')
            shift = float(np.clip(0.0, shift_low, shift_high))
            world_shift = rotate(np.array([0.0, shift, 0.0]),
                                 vector(tcp.transform.rotation), tcp.transform.rotation.w)
            arm_shift = rotate(world_shift, vector(arm.transform.rotation), arm.transform.rotation.w)
            arm_shift[2] = 0.0
            arm_shift *= min(1.0, 0.008 / max(float(np.linalg.norm(arm_shift)), 1e-9))
            return clearance, arm_shift, cartridge.header.stamp

        def released_geometry():
            if not dock_ready() or not fresh_fingers():
                raise RuntimeError('Missing recent carrier or finger measurement during withdrawal')
            if not all(abs(q - RELEASE_FINGER_POSITION) <= 0.001 for q in finger_sample[1]):
                raise RuntimeError(f'Fingers left their open position: {finger_sample[1]} m')
            margin, _, low, high = node.report_hover(include_floor=True, log=False)
            # Gazebo contact resolution can put the shell a few micrometres
            # into a lip. Allow at most 0.1 mm during supported release.
            if not (margin >= -0.1 and -0.003 <= low <= high):
                raise RuntimeError(f'Cartridge outside the bay: margin {margin:.4f} mm, '
                                   f'floor span [{low*1000:.2f}, {high*1000:.2f}] mm')
            return low, high

        def wait_for_support(label, max_high, dwell):
            # All four corners must stay within 1 mm of one reference for the
            # entire window, on fresh measurements from the simulated clock.
            deadline = node.get_clock().now().nanoseconds + 5_000_000_000
            reference = None
            since = None
            while True:
                low, high = released_geometry()
                pose = node.cartridge_truth
                stamp = Time.from_msg(pose.header.stamp).nanoseconds
                rotation = pose.transform.rotation
                corners = vector(pose.transform.translation) + rotate(
                    BASE_CORNERS, vector(rotation), rotation.w)
                if low > 0.002 or high > max_high:
                    reference = None
                elif (reference is None or stamp < since or
                      np.linalg.norm(corners - reference, axis=1).max() > 0.001):
                    reference, since = corners, stamp
                elif stamp - since >= dwell * 1e9:
                    node.report_hover(label)
                    node.get_logger().info(f'{label}: base stable at '
                                           f'[{low*1000:.2f}, {high*1000:.2f}] mm above floor')
                    return low, high
                if node.get_clock().now().nanoseconds >= deadline:
                    raise RuntimeError(f'{label}: stable support unconfirmed; floor span '
                                       f'[{low*1000:.2f}, {high*1000:.2f}] mm')
                simulation_wait(0.1)

        # One edge may still be settling while the open hooks flank the handle.
        # Confirm support before withdrawal, and full seating once they clear.
        low_start, high_start = wait_for_support('Release support', 0.025, 0.5)
        if node.payload_compensation:
            set_payload('empty')
            low_start, high_start = wait_for_support('Payload unloaded support', 0.025, 0.5)

        def guard_retreat():
            low, high = released_geometry()
            if low > min(0.002, low_start + 0.002) or high > min(0.025, high_start + 0.002):
                raise RuntimeError(f'Cartridge rising during withdrawal; base '
                                   f'[{low*1000:.2f}, {high*1000:.2f}] mm above floor')

        disengage = node.create_client(Trigger, '/iiwa/disengage_handle')
        wait_until(disengage.service_is_ready, 'handle disengagement service')
        await_placement_motion(guard=guard_retreat)
        total_shift = 0.0
        try:
            for attempt in range(4):
                clearance, shift, stamp = hook_geometry()
                if clearance >= 0.002:
                    node.get_logger().info(
                        f'Handle-to-hook clearance PASS: {clearance*1000:.2f} mm')
                    break
                if attempt == 3:
                    raise RuntimeError(f'Handle disengagement did not converge; clearance '
                                       f'{clearance*1000:.2f} mm')
                guard_retreat()
                total_shift += float(np.linalg.norm(shift))
                if total_shift > 0.02401:
                    raise RuntimeError('Handle disengagement exceeded 24 mm total travel')
                command = PoseStamped()
                command.header.frame_id = 'iiwa_link_0'
                command.header.stamp = stamp
                command.pose.position.x = float(shift[0])
                command.pose.position.y = float(shift[1])
                command.pose.orientation.w = 1.0
                send_correction(command)
                response = request(disengage, Trigger.Request(), 'handle disengagement')
                if not response.success:
                    raise RuntimeError(response.message)
                node.get_logger().info(
                    f'Handle disengagement {attempt+1}: correction '
                    f'[{shift[0]*1000:+.2f}, {shift[1]*1000:+.2f}] mm; '
                    f'hook clearance {clearance*1000:.2f} mm (Gazebo feedback)')
                await_placement_motion(guard=guard_retreat)
        except (RuntimeError, TransformException):
            stopped = request(hold, Trigger.Request(), 'hold after disengagement failure')
            node.get_logger().error(stopped.message)
            raise

        retreat = node.create_client(Trigger, '/iiwa/retreat_cartridge')
        await_placement_motion(guard=guard_retreat)
        response = request(retreat, Trigger.Request(), 'vertical retreat after opening')
        if not response.success:
            raise RuntimeError(response.message)
        node.get_logger().info(response.message)
        try:
            await_placement_motion(guard=guard_retreat)
        except RuntimeError:
            stopped = request(hold, Trigger.Request(), 'hold after withdrawal failure')
            node.get_logger().error(stopped.message)
            raise
        wait_for_support('After retreat', 0.005, 1.0)
        elapsed = (node.get_clock().now() - handling_start).nanoseconds / 1e9
        node.get_logger().info(
            'Placement PASS: gripper open, arm withdrawn, cartridge stable on the bay floor '
            f'| grasp-to-deposit {elapsed:.1f} sim s')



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
        if rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
