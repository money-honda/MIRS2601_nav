from pathlib import Path
import re
import yaml

root = Path.home() / 'mirs260x_migration'
pkg = root / 'src/mirs'
(pkg / 'scripts/offline_fixture.py').write_text('''#!/usr/bin/env python3
"""Stationary synthetic sensors for isolated offline validation only."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

class Fixture(Node):
    def __init__(self):
        super().__init__('offline_fixture')
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.timer = self.create_timer(0.1, self.publish)
    def publish(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / 359
        scan.range_min = 0.15
        scan.range_max = 20.0
        scan.scan_time = 0.1
        scan.ranges = [float('inf')] * 360
        self.scan.publish(scan)

def main():
    rclpy.init()
    node = Fixture()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == '__main__': main()
''')
(pkg / 'scripts/offline_fixture.py').chmod(0o755)
(pkg / 'launch/offline_check.launch.py').write_text('''import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg = get_package_share_directory('mirs')
    nav = get_package_share_directory('nav2_bringup')
    params = os.path.join(pkg, 'config', 'navigation', 'nav2_params.yaml')
    map_file = os.path.join(pkg, 'maps', 'rouka7.yaml')
    # No Agent, serial driver, parameters publisher, RViz or AMCL.
    # Fixed transforms are a stationary TEST fixture, not robot odometry.
    transforms = []
    for parent, child in [('map', 'odom'), ('odom', 'base_link'), ('base_link', 'laser')]:
        transforms.append(Node(package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x','0','--y','0','--z','0','--yaw','0','--pitch','0','--roll','0',
                       '--frame-id', parent, '--child-frame-id', child]))
    return LaunchDescription(transforms + [
        Node(package='mirs', executable='offline_fixture.py'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': map_file, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map_check',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(nav, 'launch', 'navigation_launch.py')),
            launch_arguments={'params_file': params, 'use_sim_time': 'false',
                              'use_composition': 'False', 'autostart': 'True'}.items())
    ])
''')
p = pkg / 'CMakeLists.txt'
s = p.read_text()
if 'scripts/offline_fixture.py' not in s:
    s = s.replace('install(PROGRAMS\n', 'install(PROGRAMS\n  scripts/offline_fixture.py\n')
p.write_text(s)

# Persist the map path through Nav2's launch rewriting; map argument still overrides it.
p = pkg / 'config/navigation/nav2_params.yaml'
s = re.sub(r'^(\s*yaml_filename:)\s*.*$', r"\1 ''", p.read_text(), flags=re.M)
p.write_text(s)

# Build context contains only source code, not the multi-GB firmware toolchain.
(root / '.dockerignore').write_text('*\n!Dockerfile.pi\n!src/\n!src/**\nsrc/**/.git\nsrc/**/__pycache__\n')
compose = yaml.safe_load((root / 'compose.pi.yaml').read_text())
compose['services']['ros']['image'] = 'mirs260x-pi:staging'
compose['services']['check'] = {
    'image': 'mirs260x-pi:staging',
    'platform': 'linux/arm64',
    'profiles': ['check'],
    'environment': {'ROS_DOMAIN_ID': '91'},
    'command': ['bash', '-c', 'source /ws/install/setup.bash && ros2 launch mirs offline_check.launch.py'],
}
(root / 'compose.pi.yaml').write_text(yaml.safe_dump(compose, sort_keys=False))
print('Isolated offline fixture and Docker check service prepared')
