import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


DEFAULT_DRIVE_SERIAL_DEVICE = os.path.join(
    '/dev/serial/by-id',
    'usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
    '44dcbf303dfbeb1193273ca4c6d924ec-if00-port0',
)
DEFAULT_LIDAR_SERIAL_PORT = os.path.join(
    '/dev/serial/by-id',
    'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_'
    '467ff0fae9766644a3df8de4a4e8cc7b-if00-port0',
)


def generate_launch_description():
    navigation_dir = get_package_share_directory('navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    slam_params_file = LaunchConfiguration('slam_params_file')
    drive_serial_device = LaunchConfiguration('drive_serial_device')
    drive_baudrate = LaunchConfiguration('drive_baudrate')
    start_micro_ros_agent = LaunchConfiguration('start_micro_ros_agent')
    start_rplidar = LaunchConfiguration('start_rplidar')
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')
    lidar_serial_baudrate = LaunchConfiguration('lidar_serial_baudrate')
    lidar_inverted = LaunchConfiguration('lidar_inverted')
    lidar_angle_compensate = LaunchConfiguration('lidar_angle_compensate')
    lidar_self_filter_radius = LaunchConfiguration('lidar_self_filter_radius')
    lidar_self_filter_sector_range = LaunchConfiguration(
        'lidar_self_filter_sector_range'
    )
    cmd_vel_output_topic = LaunchConfiguration('cmd_vel_output_topic')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_roll = LaunchConfiguration('laser_roll')
    laser_pitch = LaunchConfiguration('laser_pitch')
    laser_yaw = LaunchConfiguration('laser_yaw')
    start_rviz = LaunchConfiguration('start_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    log_level = LaunchConfiguration('log_level')

    slam_launch_file = os.path.join(
        navigation_dir,
        'launch',
        'slam_with_rplidar_s1.launch.py',
    )
    nav2_launch_file = os.path.join(
        navigation_dir,
        'launch',
        'nav2_minimal.launch.py',
    )
    default_nav2_params = os.path.join(
        navigation_dir,
        'config',
        'nav2_params.yaml',
    )
    default_slam_params = os.path.join(
        navigation_dir,
        'config',
        'slam_toolbox_params.yaml',
    )
    default_rviz_config = os.path.join(
        navigation_dir,
        'rviz',
        'virtual_nav.rviz',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=default_nav2_params,
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_slam_params,
        ),
        DeclareLaunchArgument(
            'drive_serial_device',
            default_value=DEFAULT_DRIVE_SERIAL_DEVICE,
            description='Stable by-id path for the drive ESP32',
        ),
        DeclareLaunchArgument('drive_baudrate', default_value='115200'),
        DeclareLaunchArgument('start_micro_ros_agent', default_value='true'),
        DeclareLaunchArgument('start_rplidar', default_value='true'),
        DeclareLaunchArgument(
            'lidar_serial_port',
            default_value=DEFAULT_LIDAR_SERIAL_PORT,
            description='Stable by-id path for the RPLIDAR S1',
        ),
        DeclareLaunchArgument('lidar_serial_baudrate', default_value='256000'),
        DeclareLaunchArgument('lidar_inverted', default_value='false'),
        DeclareLaunchArgument('lidar_angle_compensate', default_value='true'),
        DeclareLaunchArgument('lidar_self_filter_radius', default_value='0.30'),
        DeclareLaunchArgument(
            'lidar_self_filter_sector_range',
            default_value='0.55',
        ),
        DeclareLaunchArgument(
            'cmd_vel_output_topic',
            default_value='/cmd_vel_nav_test',
            description='Use /cmd_vel only after the live map and TF are stable',
        ),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.19'),
        DeclareLaunchArgument('laser_roll', default_value='0.0'),
        DeclareLaunchArgument('laser_pitch', default_value='0.0'),
        DeclareLaunchArgument('laser_yaw', default_value='3.141592653589793'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz_config),
        DeclareLaunchArgument('log_level', default_value='info'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_file),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
                'drive_serial_device': drive_serial_device,
                'drive_baudrate': drive_baudrate,
                'start_micro_ros_agent': start_micro_ros_agent,
                'start_rplidar': start_rplidar,
                'lidar_serial_port': lidar_serial_port,
                'lidar_serial_baudrate': lidar_serial_baudrate,
                'lidar_inverted': lidar_inverted,
                'lidar_angle_compensate': lidar_angle_compensate,
                'lidar_self_filter_radius': lidar_self_filter_radius,
                'lidar_self_filter_sector_range': lidar_self_filter_sector_range,
                'laser_x': laser_x,
                'laser_y': laser_y,
                'laser_z': laser_z,
                'laser_roll': laser_roll,
                'laser_pitch': laser_pitch,
                'laser_yaw': laser_yaw,
                'start_rviz': start_rviz,
                'rviz_config': rviz_config,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'params_file': nav2_params_file,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'odom_topic': '/odom',
                'cmd_vel_output_topic': cmd_vel_output_topic,
                'start_robot_state_publisher': 'false',
                'start_localization': 'false',
                'publish_fake_map_tf': 'false',
                'publish_fake_odom_tf': 'false',
                'amcl_tf_broadcast': 'false',
                'log_level': log_level,
            }.items(),
        ),
    ])
