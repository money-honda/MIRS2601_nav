"""Jetson: LiDAR -> (self filter) -> SLAM -> /map_dynamic.

Same processes `make up` starts on the Pi 5 (tools/mirs_command.py), minus the ESP32 agent, the guard,
the encoder odometry, navigation and the loopback map export (live_map_http), which stay on the Pi 5 and are reached over DDS (/odom, /cmd_vel_safe, /rc_debug).
"""
from pathlib import Path
import sys
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

TOOLS = Path('/work/pi5/mirs260x_migration/tools')
LIDAR = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_467ff0fae9766644a3df8de4a4e8cc7b-if00-port0'
sys.path.insert(0, str(TOOLS))


def python(script):
    return ExecuteProcess(cmd=['python3', str(TOOLS / script)], cwd=str(TOOLS), output='screen', respawn=True, respawn_delay=2)


def generate_launch_description():
    from self_filter_model import active_model
    filtering = active_model() is not None  # as mirs_command.start('lidar'): raw scan -> filter -> /scan
    lidar = Node(package='sllidar_ros2', executable='sllidar_node', output='screen', respawn=True, respawn_delay=2,
                 parameters=[{'serial_port': LIDAR, 'serial_baudrate': 256000, 'frame_id': 'laser',
                              'inverted': False, 'angle_compensate': True}],
                 remappings=[('/scan', '/scan_raw')] if filtering else [])
    mapping = IncludeLaunchDescription(  # base_link->laser static TF + slam_toolbox (same arguments as mirs_command)
        PythonLaunchDescriptionSource(str(TOOLS / 'mobile-mapping/mapping.launch.py')),
        launch_arguments={'laser_x': '0.005', 'laser_y': '-0.005', 'laser_z': '0.405',
                          'laser_yaw': '3.141592653589793'}.items())
    return LaunchDescription([lidar, *([python('scan_self_filter.py')] if filtering else []),
                              python('dynamic_map.py'), python('lidar_reference_frame.py'), mapping])
