"""PC/WSL file -> ROS String. No motion publisher; original timestamps retained."""
import json
from pathlib import Path
import time
from person_target import CameraTarget


class PacketReader:
    def __init__(self, path):
        self.path = Path(path)
        self.source = None
        self.sequence = -1
        self.stamp = -1.

    def read(self, now):
        if self.path.stat().st_size > 8192:
            raise ValueError('Camera packet is too large')
        data = json.loads(self.path.read_text(encoding='utf-8-sig'))
        packet = CameraTarget.parse(data)
        if not -.1 <= now-packet.stamp <= .5:
            raise ValueError('Camera packet is old or PC/Pi clocks disagree')
        if packet.source == self.source and packet.seq <= self.sequence:
            return None
        # A new source is forwarded; an armed controller treats it as target loss.
        if packet.stamp < self.stamp:
            raise ValueError('Out-of-order camera timestamp')
        self.source, self.sequence, self.stamp = packet.source, packet.seq, packet.stamp
        return data


def main(path):
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    rclpy.init()
    node = rclpy.create_node('person_target_file_bridge')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    publisher = node.create_publisher(String, '/person_target', qos)
    reader = PacketReader(path)
    last_warning = [0.]

    def tick():
        try:
            data = reader.read(time.time())
            if data is not None:
                message = String(); message.data = json.dumps(data, allow_nan=False)
                publisher.publish(message)
        except (OSError, ValueError, KeyError, TypeError) as error:
            # Silence is safe: receiver expires by the measurement's timestamp.
            if time.monotonic()-last_warning[0] > 5:
                node.get_logger().warning(str(error)); last_warning[0] = time.monotonic()
    node.create_timer(.05, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
