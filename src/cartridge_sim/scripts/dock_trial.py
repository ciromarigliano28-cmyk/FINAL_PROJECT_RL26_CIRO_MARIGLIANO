#!/usr/bin/env python3
"""Run a docking trial from the workshop's default spawn."""

import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

from visual_dock import VisualDock


class DockTrial(VisualDock):
    def __init__(self):
        super().__init__()
        self.active = False
        self.drop_until = None
        self.recovered = False
        self.inject_loss = self.declare_parameter('inject_loss', True).value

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
        request = action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, request, timeout_sec=10.0)
        if not request.done() or not request.result().accepted:
            raise RuntimeError('Nav2 goal was not accepted')
        handle = request.result()
        try:
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(self, result, timeout_sec=120.0)
            if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('Nav2 did not reach the approach goal')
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
        node.started = time.monotonic()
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
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(f'Dock trial incomplete: {error}')
        return 1
    finally:
        if node.active and rclpy.ok():
            for _ in range(3):
                node.command.publish(Twist())
                time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
