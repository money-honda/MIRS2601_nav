#!/usr/bin/env python3

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class MirsPatrol(Node):
    def __init__(self):
        super().__init__('mirs_patrol')

        self.declare_parameter('action_name', 'navigate_to_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('waypoints', ['0.5,0.0,0.0'])
        self.declare_parameter('loop', False)
        self.declare_parameter('start_delay_sec', 0.0)
        self.declare_parameter('server_timeout_sec', 30.0)
        self.declare_parameter('goal_timeout_sec', 0.0)

        self.action_name = self.get_parameter('action_name').value
        self.frame_id = self.get_parameter('frame_id').value
        self.waypoints = self._parse_waypoints(self.get_parameter('waypoints').value)
        self.loop = bool(self.get_parameter('loop').value)
        self.start_delay_sec = float(self.get_parameter('start_delay_sec').value)
        self.server_timeout_sec = float(self.get_parameter('server_timeout_sec').value)
        self.goal_timeout_sec = float(self.get_parameter('goal_timeout_sec').value)

        self.client = ActionClient(self, NavigateToPose, self.action_name)
        self._last_feedback_time = 0.0

    def _parse_waypoints(self, raw_waypoints):
        waypoints = []
        for index, item in enumerate(raw_waypoints):
            try:
                values = [float(value.strip()) for value in str(item).split(',')]
            except ValueError as exc:
                raise ValueError(
                    f'waypoints[{index}] must be "x,y,yaw_rad": {item}'
                ) from exc

            if len(values) != 3:
                raise ValueError(f'waypoints[{index}] must have 3 values: {item}')

            waypoints.append(tuple(values))

        if not waypoints:
            raise ValueError('at least one waypoint is required')

        return waypoints

    def _make_goal(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.pose.pose.orientation.w = math.cos(yaw * 0.5)
        return goal

    def _feedback_callback(self, feedback_msg):
        now = time.monotonic()
        if now - self._last_feedback_time < 2.0:
            return

        feedback = feedback_msg.feedback
        self._last_feedback_time = now
        self.get_logger().info(
            'distance_remaining=%.2f recoveries=%d'
            % (feedback.distance_remaining, feedback.number_of_recoveries)
        )

    def _spin_until_future(self, future):
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.done()

    def _send_waypoint(self, index, waypoint):
        x, y, yaw = waypoint
        self.get_logger().info(
            'sending waypoint %d/%d: x=%.3f y=%.3f yaw=%.3f'
            % (index + 1, len(self.waypoints), x, y, yaw)
        )

        send_future = self.client.send_goal_async(
            self._make_goal(x, y, yaw),
            feedback_callback=self._feedback_callback,
        )
        if not self._spin_until_future(send_future):
            return False

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('waypoint %d was rejected' % (index + 1))
            return False

        result_future = goal_handle.get_result_async()
        start_time = time.monotonic()

        while rclpy.ok() and not result_future.done():
            if self.goal_timeout_sec > 0.0:
                elapsed = time.monotonic() - start_time
                if elapsed > self.goal_timeout_sec:
                    self.get_logger().error(
                        'waypoint %d timed out after %.1f sec'
                        % (index + 1, elapsed)
                    )
                    cancel_future = goal_handle.cancel_goal_async()
                    self._spin_until_future(cancel_future)
                    return False
            rclpy.spin_once(self, timeout_sec=0.1)

        if not result_future.done():
            return False

        status = result_future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                'waypoint %d failed with status %d' % (index + 1, status)
            )
            return False

        self.get_logger().info('waypoint %d reached' % (index + 1))
        return True

    def run(self):
        if self.start_delay_sec > 0.0:
            self.get_logger().info(
                'waiting %.1f sec before patrol start' % self.start_delay_sec
            )
            time.sleep(self.start_delay_sec)

        self.get_logger().info('waiting for action server: %s' % self.action_name)
        if not self.client.wait_for_server(timeout_sec=self.server_timeout_sec):
            self.get_logger().error(
                'action server was not available within %.1f sec'
                % self.server_timeout_sec
            )
            return 1

        while rclpy.ok():
            for index, waypoint in enumerate(self.waypoints):
                if not self._send_waypoint(index, waypoint):
                    return 1

            if not self.loop:
                break

        self.get_logger().info('patrol complete')
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 1

    try:
        node = MirsPatrol()
        exit_code = node.run()
    except Exception as exc:
        if node is not None:
            node.get_logger().error(str(exc))
        else:
            print(exc)
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
