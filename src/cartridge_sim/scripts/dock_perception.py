#!/usr/bin/env python3
"""Estimate the pose of the pedestal rib plane in the camera optical frame."""

import cv2
import numpy as np


def rib_model(center_x, height):
    # Measured from workshop.sdf, origin at rib-plane center (height 0.38 m).
    left, right = center_x - 0.0225, center_x + 0.0225
    bottom = 0.12
    top = bottom - height
    return [(left, top, 0), (right, top, 0),
            (right, bottom, 0), (left, bottom, 0)]


OBJECT_POINTS = np.array(rib_model(-0.105, 0.16) + rib_model(0.105, 0.24),
                         dtype=np.float64)


def detect_ribs(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (90, 65, 24), (125, 255, 255))
    contours, hierarchy = cv2.findContours(blue, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return None

    pairs = []
    for parent, plate in enumerate(contours):
        if cv2.contourArea(plate) < 200:
            continue
        ribs = []
        for index, contour in enumerate(contours):
            if hierarchy[0, index, 3] != parent:
                continue
            area = cv2.contourArea(contour)
            if area < 20:
                continue
            perimeter = cv2.arcLength(contour, True)
            corners = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
            if len(corners) > 4:
                # Close views can expose a thin side face on the rib silhouette.
                corners = cv2.approxPolyDP(contour, 0.035 * perimeter, True)
            if len(corners) != 4 or not cv2.isContourConvex(corners):
                # Quantized 1-px corners on narrow ribs can yield 5-6 vertices;
                # accept a fitted rotated rectangle when rectangularity is high.
                rect = cv2.minAreaRect(contour)
                rw, rh = rect[1]
                if rw <= 0 or rh <= 0 or area / (rw * rh) < 0.78:
                    continue
                corners = cv2.boxPoints(rect).astype(np.float32)
            _, _, width, height = cv2.boundingRect(corners)
            if height < 2 * width:
                continue
            points = sorted(corners.reshape(4, 2), key=lambda point: point[1])
            top = sorted(points[:2], key=lambda point: point[0])
            bottom = sorted(points[2:], key=lambda point: point[0], reverse=True)
            ribs.append((height, np.array(top + bottom, dtype=np.float64)))
        if len(ribs) == 2:
            (short, left), (tall, right) = sorted(ribs, key=lambda rib: rib[1][:, 0].mean())
            if 1.15 <= tall / short <= 2.0:
                pairs.append(np.vstack((left, right)))
    return pairs[0] if len(pairs) == 1 else None


def estimate_pose(points, intrinsics, distortion):
    count, rotations, translations, _ = cv2.solvePnPGeneric(
        OBJECT_POINTS, points, intrinsics, distortion, flags=cv2.SOLVEPNP_IPPE)
    solutions = []
    for rotation, translation in zip(rotations[:count], translations[:count]):
        matrix, _ = cv2.Rodrigues(rotation)
        depths = (OBJECT_POINTS @ matrix.T + translation.ravel())[:, 2]
        # The upright pedestal faces the forward-facing camera in the approach bay.
        if np.any(depths <= 0) or matrix[1, 1] < 0.95 or matrix[2, 2] < 0.5:
            continue
        pixels, _ = cv2.projectPoints(
            OBJECT_POINTS, rotation, translation, intrinsics, distortion)
        pixels = pixels.reshape(-1, 2)
        rms = np.sqrt(np.mean(np.sum((pixels - points) ** 2, axis=1)))
        solutions.append((rms, rotation.ravel(), translation.ravel(), pixels))
    return min(solutions, key=lambda solution: solution[0], default=None)


def estimate_upright_pose(points, intrinsics, distortion):
    """Fit yaw and translation with rib Y aligned to optical down."""
    rays = cv2.undistortPoints(points.reshape(-1, 1, 2), intrinsics, distortion)
    u, v = rays.reshape(-1, 2).T
    system = np.zeros((2 * len(points), 3))
    system[::2, 0], system[1::2, 1] = 1, 1
    system[::2, 2], system[1::2, 2] = -u, -v
    inverse = np.linalg.pinv(system)

    def fit(yaw):
        rotation = np.array([0.0, yaw, 0.0])
        matrix, _ = cv2.Rodrigues(rotation)
        x, y, z = (OBJECT_POINTS @ matrix.T).T
        rhs = np.column_stack((u * z - x, v * z - y)).ravel()
        translation = inverse @ rhs
        if np.any(z + translation[2] <= 0):
            return float('inf'), rotation, translation
        projected, _ = cv2.projectPoints(
            OBJECT_POINTS, rotation, translation, intrinsics, distortion)
        rms = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - points) ** 2, axis=1)))
        return rms, rotation, translation

    # Search both yaw signs, then refine around the best reprojection.
    limit = np.deg2rad(60)
    low, high = -limit, limit
    for samples in (25, 11, 11):
        candidates = np.linspace(low, high, samples)
        result = min(map(fit, candidates), key=lambda solution: solution[0])
        step = (high - low) / (samples - 1)
        yaw = result[1][1]
        low, high = max(-limit, yaw - step), min(limit, yaw + step)
    return result


def upright_reprojection_limit(rib_height):
    # At close range the ribs can expose their 30 mm side faces. The detector
    # fits their silhouettes, so the bias from the planar model grows in pixels.
    return float(np.clip(0.03 * rib_height + 0.02 * max(0.0, rib_height - 140.0), 2.0, 8.0))


def exchange_goal(rotation, translation, standoff):
    """Return the desired base pose in the current base's forward-left plane."""
    base_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    normal = base_from_optical @ cv2.Rodrigues(rotation)[0][:, 2]
    yaw = np.arctan2(normal[1], normal[0])
    rib_center = base_from_optical @ translation + [0.38, 0.0, 0.43]
    return np.array([rib_center[0] - standoff * np.cos(yaw),
                     rib_center[1] - standoff * np.sin(yaw), yaw])


def carrier_in_arm_frame(x, y, yaw, standoff):
    """Invert base-from-goal and compose with the pedestal calibration."""
    c, s = np.cos(yaw), np.sin(yaw)
    # The rib plane is 300 mm in front of the pedestal axis.
    return -0.30 - standoff - c * x - s * y, s * x - c * y, -yaw


def main():
    import rclpy
    from cv_bridge import CvBridge, CvBridgeError
    from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from std_msgs.msg import Bool
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import TransformBroadcaster
    from cartridge_cycle.vision_overlay import VisionOverlay

    class DockPerception(Node):
        def __init__(self):
            super().__init__('dock_perception')
            self.bridge = CvBridge()
            # Distance from the exchange bay center to the plane of the rib faces.
            self.standoff = self.declare_parameter('dock_standoff', 0.66).value
            self.goal = self.create_publisher(PoseStamped, '/carrier/dock/exchange_goal', 1)
            self.transforms = (TransformBroadcaster(self)
                               if self.declare_parameter('publish_transfer_frames', True).value else None)
            self.compare = self.declare_parameter('compare_upright', False).value
            if self.compare:
                self.comparison = self.create_publisher(PoseArray, '/carrier/dock/pose_comparison', 1)
            self.info = None
            self.pedestal_missing = None
            self.image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.camera_subscriptions = []
            self.enabled = False
            self.overlay = VisionOverlay(self, self.bridge, '/carrier/dock/overlay', 'Carrier docking')
            phase_controlled = self.declare_parameter('phase_controlled', False).value
            if phase_controlled:
                self.create_subscription(Bool, '/carrier/dock/vision_enabled',
                    lambda msg: self.enable_vision(msg.data),
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.get_logger().info('Dock vision idle during navigation')
            else:
                self.enable_vision(True)
            self.pose = self.create_publisher(PoseStamped, '/carrier/dock/pedestal_pose', 1)

        def enable_vision(self, enabled):
            if enabled == self.enabled:
                return
            self.enabled = enabled
            self.overlay.set_active(enabled)
            if enabled:
                self.camera_subscriptions = [
                    self.create_subscription(CameraInfo, '/carrier/dock_camera/camera_info',
                                             self.on_info, self.image_qos),
                    self.create_subscription(Image, '/carrier/dock_camera/image_raw',
                                             self.on_image, self.image_qos)]
            else:
                for subscription in self.camera_subscriptions:
                    self.destroy_subscription(subscription)
                self.camera_subscriptions.clear()
                self.info = None
                self.pedestal_missing = None
            self.get_logger().info('Dock vision ' + ('ON' if enabled else 'OFF'))

        def on_info(self, info):
            self.info = info

        def on_image(self, msg):
            if not self.enabled:
                return
            stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            age_ns = self.get_clock().now().nanoseconds - stamp_ns
            if not 0 <= age_ns <= 350_000_000:
                self.get_logger().warning('Dock image too old; skipping queued frame',
                                          throttle_duration_sec=5.0)
                return
            try:
                image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except CvBridgeError as error:
                self.get_logger().warning(str(error), throttle_duration_sec=5.0)
                return
            debug = self.overlay.wants_frame(msg.header)
            preview = image.copy() if debug else None
            status = 'Waiting for camera calibration'
            accepted = False
            info = self.info
            if (info is not None and info.k[0] > 0 and info.k[4] > 0
                    and info.header.frame_id == msg.header.frame_id
                    and (info.width, info.height) == (msg.width, msg.height)):
                status = 'Pedestal not detected'
                points = detect_ribs(image)
                if points is not None:
                    status = 'Pose rejected'
                    if debug:
                        for rib in np.split(points.astype(np.int32), 2):
                            cv2.polylines(preview, [rib], True, (0, 255, 0), 2)
                    intrinsics = np.asarray(info.k).reshape(3, 3)
                    distortion = np.asarray(info.d)
                    solution = estimate_pose(points, intrinsics, distortion)
                    pose = None
                    if solution is not None:
                        rms, rotation, translation, _ = solution
                        status = f'IPPE RMS: {rms:.2f} px'
                        if rms <= 2.0:
                            pose = self.make_pose(msg.header, rotation, translation)
                            self.pose.publish(pose)
                    if self.compare or debug or self.goal.get_subscription_count():
                        rms, rotation, translation = estimate_upright_pose(
                            points, intrinsics, distortion)
                        limit = upright_reprojection_limit(float(np.ptp(points[4:, 1])))
                        status += f' | Upright: {rms:.2f}/{limit:.2f} px'
                        if rms <= limit:
                            accepted = True
                            upright = self.make_pose(msg.header, rotation, translation)
                            self.publish_exchange_goal(upright, rotation, translation)
                            if debug:
                                gx, gy, gyaw = exchange_goal(rotation, translation, self.standoff)
                                status = (f'SERVO dx={gx:+.2f}m dy={gy:+.2f}m '
                                          f'yaw={np.degrees(gyaw):+.1f}deg RMS={rms:.2f}px')
                            if self.compare and pose is not None:
                                pair = PoseArray(header=msg.header, poses=[pose.pose, upright.pose])
                                self.comparison.publish(pair)
                        else:
                            status += ' (upright rejected)'
                        if debug and np.isfinite(rms):
                            projected, _ = cv2.projectPoints(
                                OBJECT_POINTS, rotation, translation, intrinsics, distortion)
                            pts_2d = projected.reshape(-1, 2)
                            for u, v in pts_2d.round().astype(int):
                                cv2.circle(preview, (int(u), int(v)), 3, (30, 185, 255), -1, cv2.LINE_AA)
                            cx, cy = int(round(pts_2d[:, 0].mean())), int(round(pts_2d[:, 1].mean()))
                            cv2.drawMarker(preview, (cx, cy), (80, 255, 140),
                                           cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)
                            mid_x = preview.shape[1] // 2
                            cv2.line(preview, (mid_x, 0), (mid_x, preview.shape[0]),
                                     (210, 210, 210), 1, cv2.LINE_AA)
            if self.goal.get_subscription_count() and not accepted:
                if status != 'Pedestal not detected':
                    self.get_logger().info(status, throttle_duration_sec=1.0)
            missing = status == 'Pedestal not detected'
            if missing and self.pedestal_missing is not True:
                self.get_logger().info('Pedestal not detected')
            self.pedestal_missing = missing
            if debug:
                self.overlay.show(preview, msg.header, status, accepted)

        def publish_transfer_frames(self, stamp, x, y, yaw):
            arm_x, arm_y, arm_yaw = carrier_in_arm_frame(x, y, yaw, self.standoff)
            if not np.isfinite([arm_x, arm_y, arm_yaw]).all():
                return

            carrier = TransformStamped()
            carrier.header.stamp = stamp
            carrier.header.frame_id = 'iiwa_link_0'
            carrier.child_frame_id = 'carrier_dock_estimate'
            carrier.transform.translation.x = float(arm_x)
            carrier.transform.translation.y = float(arm_y)
            carrier.transform.translation.z = -0.70
            carrier.transform.rotation.z = float(np.sin(arm_yaw / 2))
            carrier.transform.rotation.w = float(np.cos(arm_yaw / 2))

            bay = TransformStamped()
            bay.header.stamp = stamp
            bay.header.frame_id = carrier.child_frame_id
            bay.child_frame_id = 'carrier_return_bay'
            # Origin and yaw of a seated spent cartridge, in the carrier frame.
            bay.transform.translation.y = 0.24
            bay.transform.translation.z = 0.61
            bay.transform.rotation.z = -2.0 ** -0.5
            bay.transform.rotation.w = 2.0 ** -0.5
            self.transforms.sendTransform([carrier, bay])

        def publish_exchange_goal(self, upright, rotation, translation):
            x, y, yaw = exchange_goal(rotation, translation, self.standoff)
            goal = PoseStamped()
            goal.header.stamp = upright.header.stamp
            goal.header.frame_id = 'base_link'
            goal.pose.position.x = float(x)
            goal.pose.position.y = float(y)
            goal.pose.orientation.z = float(np.sin(yaw / 2))
            goal.pose.orientation.w = float(np.cos(yaw / 2))
            self.goal.publish(goal)
            if self.transforms:
                self.publish_transfer_frames(goal.header.stamp, x, y, yaw)
            if self.compare:
                self.get_logger().info(
                    f'Exchange goal | forward: {x:+.3f} m | left: {y:+.3f} m | '
                    f'yaw: {np.degrees(yaw):+.1f} deg', throttle_duration_sec=1.0)

        def make_pose(self, header, rotation, translation):
            pose = PoseStamped()
            pose.header = header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, translation)
            angle = np.linalg.norm(rotation)
            pose.pose.orientation.w = float(np.cos(angle / 2))
            if angle > 1e-12:
                axis = rotation * (np.sin(angle / 2) / angle)
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z = map(float, axis)
            return pose

    rclpy.init()
    node = DockPerception()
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
