#!/usr/bin/env python3

import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer
from rclpy.node import Node
from std_msgs.msg import Empty


class FakeNavigateToPose(Node):
    def __init__(self):
        super().__init__('fake_navigate_to_pose')

        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('result', 'succeed')
        self.declare_parameter('delay_sec', 0.2)
        self.declare_parameter('feedback_period_sec', 0.1)

        self.action_name = self.get_parameter('action_name').value
        self.result_mode = self.get_parameter('result').value
        self.delay_sec = float(self.get_parameter('delay_sec').value)
        self.feedback_period_sec = float(
            self.get_parameter('feedback_period_sec').value
        )

        self.server = ActionServer(
            self,
            NavigateToPose,
            self.action_name,
            execute_callback=self.execute_callback,
        )
        self.get_logger().info(
            'fake NavigateToPose server ready: %s' % self.action_name
        )

    def execute_callback(self, goal_handle):
        pose = goal_handle.request.pose.pose
        self.get_logger().info(
            'accepted goal: x=%.3f y=%.3f' % (
                pose.position.x,
                pose.position.y,
            )
        )

        start_time = time.monotonic()
        while rclpy.ok():
            elapsed = time.monotonic() - start_time
            if elapsed >= self.delay_sec:
                break

            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('goal canceled')
                return self._make_result()

            feedback = NavigateToPose.Feedback()
            feedback.current_pose = goal_handle.request.pose
            feedback.distance_remaining = max(0.0, float(self.delay_sec - elapsed))
            feedback.number_of_recoveries = 0
            goal_handle.publish_feedback(feedback)
            time.sleep(max(0.01, self.feedback_period_sec))

        if self.result_mode == 'abort':
            goal_handle.abort()
            self.get_logger().info('goal aborted by fake server')
        else:
            goal_handle.succeed()
            self.get_logger().info('goal succeeded by fake server')

        return self._make_result()

    def _make_result(self):
        result = NavigateToPose.Result()
        result.result = Empty()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = FakeNavigateToPose()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
