#!/usr/bin/env python3

import math
import os

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros
import yaml


class DummyLidar(Node):
    def __init__(self):
        super().__init__('dummy_lidar')

        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('frame_id', 'laser')
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('map', '')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment_deg', 1.0)
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('ray_step', 0.025)
        self.declare_parameter('virtual_obstacles', '')

        scan_topic = self.get_parameter('scan_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.map_frame_id = self.get_parameter('map_frame_id').value
        self.angle_min = float(self.get_parameter('angle_min').value)
        self.angle_max = float(self.get_parameter('angle_max').value)
        self.angle_increment = math.radians(
            float(self.get_parameter('angle_increment_deg').value)
        )
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.ray_step = float(self.get_parameter('ray_step').value)
        self.virtual_obstacles = self._parse_virtual_obstacles(
            self.get_parameter('virtual_obstacles').value
        )
        publish_rate = float(self.get_parameter('publish_rate').value)

        self.scan_count = (
            int(round((self.angle_max - self.angle_min) / self.angle_increment)) + 1
        )
        self.map_info = self._load_map(self.get_parameter('map').value)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(LaserScan, scan_topic, 10)
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_scan)

        self.get_logger().info(
            'dummy lidar ready: topic=%s frame=%s beams=%d map=%s virtual_obstacles=%d'
            % (
                scan_topic,
                self.frame_id,
                self.scan_count,
                self.map_info['image_path'] if self.map_info else 'none',
                len(self.virtual_obstacles),
            )
        )

    def _parse_virtual_obstacles(self, obstacle_specs):
        obstacles = []
        if not obstacle_specs:
            return obstacles

        for raw_spec in str(obstacle_specs).split(';'):
            spec = raw_spec.strip()
            if not spec:
                continue

            try:
                shape, values = spec.split(':', 1)
                numbers = [float(value.strip()) for value in values.split(',')]
            except ValueError as exc:
                self.get_logger().warn('invalid virtual obstacle "%s": %s' % (spec, exc))
                continue

            if shape == 'rect' and len(numbers) == 4:
                min_x, min_y, max_x, max_y = numbers
                obstacles.append({
                    'type': 'rect',
                    'min_x': min(min_x, max_x),
                    'min_y': min(min_y, max_y),
                    'max_x': max(min_x, max_x),
                    'max_y': max(min_y, max_y),
                })
            elif shape == 'circle' and len(numbers) == 3:
                center_x, center_y, radius = numbers
                obstacles.append({
                    'type': 'circle',
                    'center_x': center_x,
                    'center_y': center_y,
                    'radius': max(0.0, radius),
                })
            else:
                self.get_logger().warn('unsupported virtual obstacle "%s"' % spec)

        return obstacles

    def _load_map(self, yaml_path):
        if not yaml_path:
            self.get_logger().warn('map parameter is empty; publishing max range scan')
            return None

        with open(yaml_path, 'r', encoding='utf-8') as map_file:
            metadata = yaml.safe_load(map_file)

        image_path = metadata['image']
        if not os.path.isabs(image_path):
            image_path = os.path.join(os.path.dirname(yaml_path), image_path)

        width, height, pixels = self._read_pgm(image_path)
        origin = metadata.get('origin', [0.0, 0.0, 0.0])
        resolution = float(metadata['resolution'])
        occupied_thresh = float(metadata.get('occupied_thresh', 0.65))
        negate = int(metadata.get('negate', 0))

        return {
            'image_path': image_path,
            'width': width,
            'height': height,
            'pixels': pixels,
            'origin_x': float(origin[0]),
            'origin_y': float(origin[1]),
            'resolution': resolution,
            'occupied_thresh': occupied_thresh,
            'negate': negate,
        }

    def _read_pgm(self, image_path):
        with open(image_path, 'rb') as pgm_file:
            magic = pgm_file.readline().strip()
            if magic not in (b'P2', b'P5'):
                raise ValueError('unsupported map image format: %s' % magic.decode())

            tokens = []
            while len(tokens) < 3:
                line = pgm_file.readline()
                if line.startswith(b'#'):
                    continue
                tokens.extend(line.split())

            width = int(tokens[0])
            height = int(tokens[1])
            max_value = int(tokens[2])

            if magic == b'P2':
                rest = pgm_file.read().split()
                values = [int(value) for value in rest]
            else:
                values = list(pgm_file.read(width * height))

        if max_value <= 0:
            raise ValueError('invalid max value in map image')

        scale = 255.0 / max_value
        pixels = [int(value * scale) for value in values]
        if len(pixels) != width * height:
            raise ValueError('map image size does not match header')
        return width, height, pixels

    def _yaw_from_quaternion(self, quaternion):
        siny_cosp = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
        cosy_cosp = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _is_occupied(self, world_x, world_y):
        if self._is_virtual_obstacle(world_x, world_y):
            return True

        if self.map_info is None:
            return False

        resolution = self.map_info['resolution']
        map_x = int((world_x - self.map_info['origin_x']) / resolution)
        map_y = int((world_y - self.map_info['origin_y']) / resolution)
        width = self.map_info['width']
        height = self.map_info['height']

        if map_x < 0 or map_y < 0 or map_x >= width or map_y >= height:
            return True

        image_y = height - 1 - map_y
        value = self.map_info['pixels'][image_y * width + map_x]
        if self.map_info['negate']:
            occupancy = value / 255.0
        else:
            occupancy = (255.0 - value) / 255.0
        return occupancy >= self.map_info['occupied_thresh']

    def _is_virtual_obstacle(self, world_x, world_y):
        for obstacle in self.virtual_obstacles:
            if obstacle['type'] == 'rect':
                if (
                    obstacle['min_x'] <= world_x <= obstacle['max_x']
                    and obstacle['min_y'] <= world_y <= obstacle['max_y']
                ):
                    return True
            elif obstacle['type'] == 'circle':
                dx = world_x - obstacle['center_x']
                dy = world_y - obstacle['center_y']
                if dx * dx + dy * dy <= obstacle['radius'] * obstacle['radius']:
                    return True
        return False

    def _raycast(self, origin_x, origin_y, angle):
        distance = self.range_min
        while distance <= self.range_max:
            ray_x = origin_x + math.cos(angle) * distance
            ray_y = origin_y + math.sin(angle) * distance
            if self._is_occupied(ray_x, ray_y):
                return distance
            distance += self.ray_step
        return self.range_max

    def _build_ranges(self):
        if self.map_info is None:
            return [self.range_max] * self.scan_count

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame_id,
                self.frame_id,
                Time(),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warn(
                'waiting for transform %s->%s: %s'
                % (self.map_frame_id, self.frame_id, str(exc)),
                throttle_duration_sec=2.0,
            )
            return [self.range_max] * self.scan_count

        origin_x = transform.transform.translation.x
        origin_y = transform.transform.translation.y
        yaw = self._yaw_from_quaternion(transform.transform.rotation)

        return [
            self._raycast(origin_x, origin_y, yaw + self.angle_min + i * self.angle_increment)
            for i in range(self.scan_count)
        ]

    def publish_scan(self):
        now = self.get_clock().now()

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.timer.timer_period_ns * 1.0e-9
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = self._build_ranges()
        self.publisher.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = DummyLidar()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
