#!/usr/bin/env python3
"""Compare live vision with Gazebo model poses while the carrier is stopped."""

import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


def rotation(q):
    vector = np.array([q.x, q.y, q.z])
    length = np.linalg.norm(vector)
    if length < 1e-12:
        return np.eye(3)
    return cv2.Rodrigues(vector * (2 * math.atan2(length, q.w) / length))[0]


# The SDF camera points along base X. Optical axes are right, down, forward.
BASE_FROM_OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
# Rib X points from the short rib (+Y) to the tall rib (-Y).
# Rib Y points down. Their cross product points along pedestal +X.
PEDESTAL_FROM_RIBS = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


class DockPoseCheck(Node):
    def __init__(self):
        super().__init__('check_dock_pose')
        self.models = {}
        self.create_subscription(PoseStamped, '/carrier/dock/exchange_goal',
                                 self.on_exchange_goal, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/carrier/dock/ground_truth',
                                 self.on_dynamic_truth, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/carrier/dock/static_truth',
                                 self.on_static_truth, qos_profile_sensor_data)
        self.create_subscription(PoseArray, '/carrier/dock/pose_comparison',
                                 self.on_pose, qos_profile_sensor_data)

    def on_exchange_goal(self, msg):
        carrier = self.models.get('carrier')
        bay = self.models.get('exchange_bay')
        if carrier is None or bay is None or msg.header.frame_id != 'base_link':
            return
        stamp, reference = msg.header.stamp, carrier.header.stamp
        age = stamp.sec - reference.sec + (stamp.nanosec - reference.nanosec) * 1e-9
        if abs(age) > 0.25:
            return

        base, target = carrier.transform, bay.transform
        base_from_world = rotation(base.rotation).T
        offset = np.array([target.translation.x - base.translation.x,
                           target.translation.y - base.translation.y,
                           target.translation.z - base.translation.z])
        forward, left, _ = base_from_world @ offset
        direction = (base_from_world @ rotation(target.rotation))[:, 0]
        expected_yaw = math.atan2(direction[1], direction[0])
        estimated = rotation(msg.pose.orientation)[:, 0]
        yaw_delta = math.atan2(estimated[1], estimated[0]) - expected_yaw
        yaw_error = math.degrees(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta)))
        self.get_logger().info(
            f'Exchange error (vision - Gazebo) | '
            f'forward: {100 * (msg.pose.position.x - forward):+.1f} cm | '
            f'left: {100 * (msg.pose.position.y - left):+.1f} cm | '
            f'yaw: {yaw_error:+.1f} deg',
            throttle_duration_sec=1.0)

    def on_dynamic_truth(self, msg):
        # The dedicated PosePublisher publishes only the carrier model pose.
        if len(msg.transforms) == 1:
            self.models['carrier'] = msg.transforms[0]
        elif msg.transforms:
            self.get_logger().warning(
                f'Expected one carrier transform, received {len(msg.transforms)}',
                throttle_duration_sec=3.0)

    def on_static_truth(self, msg):
        for item in msg.transforms:
            if item.child_frame_id in ('arm_pedestal', 'exchange_bay'):
                self.models[item.child_frame_id] = item

    def on_pose(self, msg):
        if msg.header.frame_id != 'carrier/base_link/dock_camera':
            return
        carrier = self.models.get('carrier')
        pedestal = self.models.get('arm_pedestal')
        if carrier is None or pedestal is None:
            self.get_logger().warning(f'Waiting for Gazebo poses (carrier={carrier is not None}, '
                                      f'pedestal={pedestal is not None})',
                                      throttle_duration_sec=3.0)
            return
        stamp = msg.header.stamp
        truth_stamp = carrier.header.stamp
        age = (stamp.sec - truth_stamp.sec
               + (stamp.nanosec - truth_stamp.nanosec) * 1e-9)
        if abs(age) > 0.25:
            self.get_logger().warning(f'Gazebo pose and image differ by {age:.3f} s',
                                      throttle_duration_sec=3.0)
            return
        base = carrier.transform
        target = pedestal.transform
        world_from_base = rotation(base.rotation)
        world_from_pedestal = rotation(target.rotation)
        optical_from_world = BASE_FROM_OPTICAL.T @ world_from_base.T
        base_position = np.array([base.translation.x, base.translation.y, base.translation.z])
        target_position = np.array([target.translation.x, target.translation.y,
                                    target.translation.z])
        camera_position = base_position + world_from_base @ [0.38, 0, 0.43]
        rib_position = target_position + world_from_pedestal @ [-0.30, 0, 0.38]
        expected = optical_from_world @ (rib_position - camera_position)
        expected_rotation = optical_from_world @ world_from_pedestal @ PEDESTAL_FROM_RIBS
        if len(msg.poses) != 2:
            return
        self.get_logger().info(
            'Optical error | ' + ' | '.join(
                f'{label}: {self.pose_error(pose, expected, expected_rotation, optical_from_world)}'
                for label, pose in zip(('IPPE', 'upright'), msg.poses)),
            throttle_duration_sec=1.0)

    @staticmethod
    def pose_error(pose, expected, expected_rotation, optical_from_world):
        measured = np.array([pose.position.x, pose.position.y, pose.position.z])
        error = measured - expected
        measured_rotation = rotation(pose.orientation)
        delta = expected_rotation.T @ measured_rotation
        # Compare the rib-plane normals in world XY, accounting for camera tilt.
        measured_normal = (optical_from_world.T @ measured_rotation[:, 2])[:2]
        expected_normal = (optical_from_world.T @ expected_rotation[:, 2])[:2]
        yaw_error = 'undefined'
        if min(np.linalg.norm(measured_normal), np.linalg.norm(expected_normal)) > 1e-6:
            cross = (expected_normal[0] * measured_normal[1]
                     - expected_normal[1] * measured_normal[0])
            dot = np.dot(expected_normal, measured_normal)
            yaw_error = f'{math.degrees(math.atan2(cross, dot)):+.1f} deg'
        angle = math.degrees(math.acos(float(np.clip((np.trace(delta) - 1) / 2, -1, 1))))
        return (f'3D: {100 * np.linalg.norm(error):.1f} cm, '
                f'rotation: {angle:.1f} deg, yaw error: {yaw_error}')


def main():
    rclpy.init()
    node = DockPoseCheck()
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
