#!/usr/bin/env python3

import asyncio
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
import websockets


class TurboWarpWebSocketGateway(Node):
    def __init__(self):
        super().__init__('turbowarp_ws_gateway')

        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('incoming_topic_name', '/turbowarp/incoming')
        self.declare_parameter('outgoing_topic_name', '/turbowarp/outgoing')

        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)
        incoming_topic_name = self.get_parameter('incoming_topic_name').value
        outgoing_topic_name = self.get_parameter('outgoing_topic_name').value

        self.loop = None
        self.connected_websockets = set()
        self.publisher = self.create_publisher(String, incoming_topic_name, 10)
        self.subscription = self.create_subscription(
            String,
            outgoing_topic_name,
            self.send_to_clients,
            10,
        )
        self.get_logger().info(
            'TurboWarp -> ROS messages publish to %s' % incoming_topic_name
        )
        self.get_logger().info(
            'ROS -> TurboWarp messages subscribe from %s' % outgoing_topic_name
        )

    async def handle_client(self, websocket):
        peer = websocket.remote_address
        self.connected_websockets.add(websocket)
        self.get_logger().info('TurboWarp client connected: %s' % (peer,))

        try:
            async for raw_message in websocket:
                response = self.receive_message(raw_message)
                await websocket.send(response)
        except websockets.exceptions.ConnectionClosed:
            self.get_logger().info('TurboWarp client disconnected: %s' % (peer,))
        finally:
            self.connected_websockets.discard(websocket)

    def receive_message(self, raw_message):
        message = String()
        message.data = str(raw_message)
        self.publisher.publish(message)

        self.get_logger().info(
            'received TurboWarp text: %s' % message.data
        )
        return 'ok'

    def send_to_clients(self, message):
        if self.loop is None:
            self.get_logger().warning('WebSocket loop is not ready')
            return

        if not self.connected_websockets:
            self.get_logger().warning(
                'no TurboWarp clients connected; dropped outgoing text: %s'
                % message.data
            )
            return

        for websocket in list(self.connected_websockets):
            future = asyncio.run_coroutine_threadsafe(
                websocket.send(message.data),
                self.loop,
            )
            future.add_done_callback(self._log_send_error)

    def _log_send_error(self, future):
        exception = future.exception()
        if exception is not None:
            self.get_logger().warning(
                'failed to send text to TurboWarp: %s' % exception
            )


def spin_ros(node):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except ExternalShutdownException:
        pass
    finally:
        executor.shutdown()


async def run_websocket_server(node):
    node.loop = asyncio.get_running_loop()
    async with websockets.serve(node.handle_client, node.host, node.port):
        node.get_logger().info(
            'WebSocket server listening on ws://%s:%d' % (node.host, node.port)
        )
        await asyncio.Future()


def main(args=None):
    rclpy.init(args=args)
    node = TurboWarpWebSocketGateway()
    ros_thread = threading.Thread(target=spin_ros, args=(node,), daemon=True)
    ros_thread.start()

    try:
        asyncio.run(run_websocket_server(node))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
