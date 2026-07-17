import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _enabled(value):
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _validate_serial_devices(context):
    start_agent = _enabled(LaunchConfiguration('start_micro_ros_agent').perform(context))
    start_lidar = _enabled(LaunchConfiguration('start_rplidar').perform(context))
    if not start_agent or not start_lidar:
        return []

    drive_device = LaunchConfiguration('drive_serial_device').perform(context)
    lidar_device = LaunchConfiguration('lidar_serial_port').perform(context)
    if os.path.realpath(drive_device) == os.path.realpath(lidar_device):
        raise RuntimeError(
            'ESP32 and RPLIDAR must use different serial devices: '
            f'{drive_device} and {lidar_device}'
        )
    return []


def generate_launch_description():
    navigation_dir = get_package_share_directory('navigation')
    rplidar_dir = get_package_share_directory('rplidar_ros')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    drive_serial_device = LaunchConfiguration('drive_serial_device')
    drive_baudrate = LaunchConfiguration('drive_baudrate')
    start_micro_ros_agent = LaunchConfiguration('start_micro_ros_agent')
    start_rplidar = LaunchConfiguration('start_rplidar')
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')
    lidar_serial_baudrate = LaunchConfiguration('lidar_serial_baudrate')
    lidar_inverted = LaunchConfiguration('lidar_inverted')
    lidar_angle_compensate = LaunchConfiguration('lidar_angle_compensate')
    cmd_vel_output_topic = LaunchConfiguration('cmd_vel_output_topic')
    publish_fake_map_tf = LaunchConfiguration('publish_fake_map_tf')
    amcl_tf_broadcast = LaunchConfiguration('amcl_tf_broadcast')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_roll = LaunchConfiguration('laser_roll')
    laser_pitch = LaunchConfiguration('laser_pitch')
    laser_yaw = LaunchConfiguration('laser_yaw')
    log_level = LaunchConfiguration('log_level')

    real_drive_launch_file = os.path.join(
        navigation_dir,
        'launch',
        'nav2_with_real_drive.launch.py',
    )
    rplidar_launch_file = os.path.join(
        rplidar_dir,
        'launch',
        'rplidar_s1_launch.py',
    )
    default_map_file = os.path.join(
        navigation_dir,
        'maps',
        'obstacle_demo_map.yaml',
    )
    default_params_file = os.path.join(
        navigation_dir,
        'config',
        'nav2_params.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map_file),
        DeclareLaunchArgument('params_file', default_value=default_params_file),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'drive_serial_device',
            default_value='/dev/ttyUSB0',
            description='Serial device connected to the drive ESP32',
        ),
        DeclareLaunchArgument('drive_baudrate', default_value='115200'),
        DeclareLaunchArgument('start_micro_ros_agent', default_value='true'),
        DeclareLaunchArgument('start_rplidar', default_value='true'),
        DeclareLaunchArgument(
            'lidar_serial_port',
            default_value='/dev/rplidar',
            description='Serial device connected to the RPLIDAR S1',
        ),
        DeclareLaunchArgument(
            'lidar_serial_baudrate',
            default_value='256000',
            description='RPLIDAR S1 serial baudrate',
        ),
        DeclareLaunchArgument('lidar_inverted', default_value='false'),
        DeclareLaunchArgument('lidar_angle_compensate', default_value='true'),
        DeclareLaunchArgument(
            'cmd_vel_output_topic',
            default_value='/cmd_vel_nav_test',
            description='Use /cmd_vel only when real motion is intended',
        ),
        DeclareLaunchArgument('publish_fake_map_tf', default_value='true'),
        DeclareLaunchArgument('amcl_tf_broadcast', default_value='false'),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.19'),
        DeclareLaunchArgument('laser_roll', default_value='0.0'),
        DeclareLaunchArgument('laser_pitch', default_value='0.0'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_validate_serial_devices),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(real_drive_launch_file),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'serial_device': drive_serial_device,
                'baudrate': drive_baudrate,
                'start_micro_ros_agent': start_micro_ros_agent,
                'start_dummy_lidar': 'false',
                'cmd_vel_output_topic': cmd_vel_output_topic,
                'publish_fake_map_tf': publish_fake_map_tf,
                'amcl_tf_broadcast': amcl_tf_broadcast,
                'laser_x': laser_x,
                'laser_y': laser_y,
                'laser_z': laser_z,
                'laser_roll': laser_roll,
                'laser_pitch': laser_pitch,
                'laser_yaw': laser_yaw,
                'log_level': log_level,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rplidar_launch_file),
            condition=IfCondition(start_rplidar),
            launch_arguments={
                'channel_type': 'serial',
                'serial_port': lidar_serial_port,
                'serial_baudrate': lidar_serial_baudrate,
                'frame_id': 'laser',
                'inverted': lidar_inverted,
                'angle_compensate': lidar_angle_compensate,
            }.items(),
        ),
    ])
