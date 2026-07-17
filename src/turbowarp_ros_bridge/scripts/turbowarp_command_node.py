#!/usr/bin/env python3

import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


class TurboWarpCommandNode(Node):
    def __init__(self):
        super().__init__('turbowarp_command_node')

        self.declare_parameter('incoming_topic_name', '/turbowarp/incoming')
        self.declare_parameter('outgoing_topic_name', '/turbowarp/outgoing')
        self.declare_parameter('cmd_vel_topic_name', '/cmd_vel')
        self.declare_parameter('navigate_action_name', 'navigate_to_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('move_publish_period_sec', 0.1)
        self.declare_parameter('default_move_duration_sec', 0.2)
        self.declare_parameter('x_to_linear_scale', 0.003)
        self.declare_parameter('r_to_angular_scale', 0.01)

        incoming_topic_name = self.get_parameter('incoming_topic_name').value
        outgoing_topic_name = self.get_parameter('outgoing_topic_name').value
        cmd_vel_topic_name = self.get_parameter('cmd_vel_topic_name').value
        self.navigate_action_name = self.get_parameter('navigate_action_name').value
        self.frame_id = self.get_parameter('frame_id').value
        self.move_publish_period_sec = float(
            self.get_parameter('move_publish_period_sec').value
        )
        if self.move_publish_period_sec <= 0.0:
            self.move_publish_period_sec = 0.1
        self.default_move_duration_sec = float(
            self.get_parameter('default_move_duration_sec').value
        )
        self.x_to_linear_scale = float(self.get_parameter('x_to_linear_scale').value)
        self.r_to_angular_scale = float(self.get_parameter('r_to_angular_scale').value)

        self.outgoing = self.create_publisher(String, outgoing_topic_name, 10)
        self.cmd_vel = self.create_publisher(Twist, cmd_vel_topic_name, 10)
        self.subscription = self.create_subscription(
            String,
            incoming_topic_name,
            self.handle_message,
            10,
        )
        self.navigate_client = ActionClient(
            self,
            NavigateToPose,
            self.navigate_action_name,
        )

        self.state = 'idle'
        self.active_cmd = ''
        self.move_timer = None
        self.move_end_time = None
        self.move_linear = 0.0
        self.move_angular = 0.0
        self.last_move_x = 0.0
        self.last_move_y = 0.0
        self.last_move_r = 0.0
        self.navigate_goal_handle = None

        self.get_logger().info('listening for TurboWarp commands on %s' % incoming_topic_name)
        self.get_logger().info('publishing TurboWarp responses to %s' % outgoing_topic_name)

    def handle_message(self, message):
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            self.publish_response(
                ok=False,
                cmd='unknown',
                event='error',
                reason='invalid_json',
            )
            return

        if not isinstance(payload, dict):
            self.publish_response(
                ok=False,
                cmd='unknown',
                event='error',
                reason='invalid_message',
            )
            return

        cmd = str(payload.get('cmd', 'unknown'))
        handler = {
            'ping': self.handle_ping,
            'log': self.handle_log,
            'stop': self.handle_stop,
            'move': self.handle_move,
            'navigate': self.handle_navigate,
            'cancel': self.handle_cancel,
            'status': self.handle_status,
        }.get(cmd)

        if handler is None:
            self.publish_response(
                ok=False,
                cmd=cmd,
                event='error',
                reason='unknown_command',
            )
            return

        handler(payload)

    def handle_ping(self, payload):
        self.publish_response(ok=True, cmd='ping', event='pong')

    def handle_log(self, payload):
        text = str(payload.get('text', ''))
        self.get_logger().info('TurboWarp log: %s' % text)
        self.publish_response(ok=True, cmd='log', event='logged', text=text)

    def handle_stop(self, payload):
        self.cancel_move_timer()
        self.cancel_navigation_goal()
        self.publish_zero_velocity()
        self.state = 'idle'
        self.active_cmd = ''
        self.publish_response(ok=True, cmd='stop', event='stopped')

    def handle_move(self, payload):
        move_values = self.parse_move_payload(payload)
        if move_values is None:
            return

        linear, angular, duration = move_values
        if duration < 0.0:
            self.publish_response(
                ok=False,
                cmd='move',
                event='error',
                reason='invalid_duration',
            )
            return

        self.cancel_move_timer()
        self.state = 'moving'
        self.active_cmd = 'move'
        self.move_linear = linear
        self.move_angular = angular
        self.move_end_time = self.get_clock().now().nanoseconds + int(
            duration * 1000000000
        )
        self.publish_velocity(linear, angular)
        self.publish_response(ok=True, cmd='move', event='started')

        if duration == 0.0:
            self.finish_move()
        else:
            self.move_timer = self.create_timer(
                self.move_publish_period_sec,
                self.tick_move,
            )

    def parse_move_payload(self, payload):
        if any(field in payload for field in ['linear', 'angular']):
            missing = self.require_fields(
                payload,
                'move',
                ['linear', 'angular', 'duration'],
            )
            if missing:
                return None

            try:
                return (
                    float(payload['linear']),
                    float(payload['angular']),
                    float(payload['duration']),
                )
            except (TypeError, ValueError):
                self.publish_response(
                    ok=False,
                    cmd='move',
                    event='error',
                    reason='invalid_field',
                )
                return None

        missing = self.require_fields(payload, 'move', ['x', 'y', 'r'])
        if missing:
            return None

        try:
            x = float(payload['x'])
            y = float(payload['y'])
            r = float(payload['r'])
            duration = float(payload.get('duration', self.default_move_duration_sec))
        except (TypeError, ValueError):
            self.publish_response(
                ok=False,
                cmd='move',
                event='error',
                reason='invalid_field',
            )
            return None

        linear = x * self.x_to_linear_scale
        angular = r * self.r_to_angular_scale
        self.last_move_x = x
        self.last_move_y = y
        self.last_move_r = r
        return linear, angular, duration

    def handle_navigate(self, payload):
        missing = self.require_fields(payload, 'navigate', ['x', 'y', 'yaw'])
        if missing:
            return

        try:
            x = float(payload['x'])
            y = float(payload['y'])
            yaw = float(payload['yaw'])
        except (TypeError, ValueError):
            self.publish_response(
                ok=False,
                cmd='navigate',
                event='error',
                reason='invalid_field',
            )
            return

        if not self.navigate_client.server_is_ready():
            self.publish_response(
                ok=False,
                cmd='navigate',
                event='failed',
                reason='server_unavailable',
            )
            return

        self.cancel_move_timer()
        self.publish_zero_velocity()
        self.state = 'navigating'
        self.active_cmd = 'navigate'
        self.publish_response(ok=True, cmd='navigate', event='started')

        send_future = self.navigate_client.send_goal_async(
            self.make_navigation_goal(x, y, yaw),
            feedback_callback=self.handle_navigation_feedback,
        )
        send_future.add_done_callback(self.handle_navigation_goal_response)

    def handle_cancel(self, payload):
        did_cancel = False

        if self.move_timer is not None:
            self.cancel_move_timer()
            self.publish_zero_velocity()
            did_cancel = True

        if self.cancel_navigation_goal():
            did_cancel = True

        self.state = 'canceled' if did_cancel else self.state
        self.active_cmd = ''
        self.publish_response(ok=True, cmd='cancel', event='canceled')

    def handle_status(self, payload):
        datas = [
            'state', self.state,
            'active_cmd', self.active_cmd,
            'move_linear', round(float(self.move_linear), 3),
            'move_angular', round(float(self.move_angular), 3),
            'move_x', round(float(self.last_move_x), 3),
            'move_y', round(float(self.last_move_y), 3),
            'move_r', round(float(self.last_move_r), 3),
            'x_to_linear_scale', self.x_to_linear_scale,
            'r_to_angular_scale', self.r_to_angular_scale,
        ]
        self.publish_response(
            ok=True,
            cmd='status',
            event='status',
            state=self.state,
            active_cmd=self.active_cmd,
            datas=datas,
        )

    def handle_navigation_feedback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.publish_response(
            ok=True,
            cmd='navigate',
            event='feedback',
            distance_remaining=round(float(feedback.distance_remaining), 3),
        )

    def handle_navigation_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.navigate_goal_handle = None
            self.state = 'error'
            self.active_cmd = ''
            self.publish_response(
                ok=False,
                cmd='navigate',
                event='failed',
                reason='rejected',
            )
            return

        self.navigate_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.handle_navigation_result)

    def handle_navigation_result(self, future):
        result = future.result()
        self.navigate_goal_handle = None
        self.active_cmd = ''

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.state = 'idle'
            self.publish_response(ok=True, cmd='navigate', event='succeeded')
        elif result.status == GoalStatus.STATUS_CANCELED:
            self.state = 'canceled'
            self.publish_response(ok=True, cmd='navigate', event='canceled')
        else:
            self.state = 'error'
            self.publish_response(
                ok=False,
                cmd='navigate',
                event='failed',
                reason='aborted',
                status=int(result.status),
            )

    def finish_move(self):
        self.cancel_move_timer()
        self.publish_zero_velocity()
        self.state = 'idle'
        self.active_cmd = ''
        self.publish_response(ok=True, cmd='move', event='succeeded')

    def cancel_move_timer(self):
        if self.move_timer is not None:
            self.move_timer.cancel()
            self.destroy_timer(self.move_timer)
            self.move_timer = None
        self.move_end_time = None

    def tick_move(self):
        if self.move_end_time is None:
            self.finish_move()
            return

        now = self.get_clock().now().nanoseconds
        if now >= self.move_end_time:
            self.finish_move()
            return

        self.publish_velocity(self.move_linear, self.move_angular)

    def cancel_navigation_goal(self):
        if self.navigate_goal_handle is None:
            return False

        self.navigate_goal_handle.cancel_goal_async()
        self.navigate_goal_handle = None
        return True

    def publish_velocity(self, linear, angular):
        twist = Twist()
        twist.linear.x = linear
        twist.angular.z = angular
        self.cmd_vel.publish(twist)

    def publish_zero_velocity(self):
        self.publish_velocity(0.0, 0.0)

    def make_navigation_goal(self, x, y, yaw):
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

    def require_fields(self, payload, cmd, fields):
        for field in fields:
            if field not in payload:
                self.publish_response(
                    ok=False,
                    cmd=cmd,
                    event='error',
                    reason='missing_field',
                    field=field,
                )
                return True
        return False

    def publish_response(self, **payload):
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, separators=(',', ':'))
        self.outgoing.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = TurboWarpCommandNode()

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
