import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node, SetRemap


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
    control_dir = get_package_share_directory('MIRS2601_robot_control')
    rplidar_dir = get_package_share_directory('rplidar_ros')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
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
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_roll = LaunchConfiguration('laser_roll')
    laser_pitch = LaunchConfiguration('laser_pitch')
    laser_yaw = LaunchConfiguration('laser_yaw')
    start_rviz = LaunchConfiguration('start_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    drive_launch_file = os.path.join(
        control_dir,
        'launch',
        'real_drive_micro_ros.launch.py',
    )
    rplidar_launch_file = os.path.join(
        rplidar_dir,
        'launch',
        'rplidar_s1_launch.py',
    )
    slam_launch_file = os.path.join(
        slam_toolbox_dir,
        'launch',
        'online_async_launch.py',
    )
    description_path = os.path.join(
        navigation_dir,
        'urdf',
        'mirs_crawler.xacro',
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
        DeclareLaunchArgument('slam_params_file', default_value=default_slam_params),
        DeclareLaunchArgument('drive_serial_device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('drive_baudrate', default_value='115200'),
        DeclareLaunchArgument('start_micro_ros_agent', default_value='true'),
        DeclareLaunchArgument('start_rplidar', default_value='true'),
        DeclareLaunchArgument('lidar_serial_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('lidar_serial_baudrate', default_value='256000'),
        DeclareLaunchArgument('lidar_inverted', default_value='false'),
        DeclareLaunchArgument('lidar_angle_compensate', default_value='true'),
        DeclareLaunchArgument('lidar_self_filter_radius', default_value='0.30'),
        DeclareLaunchArgument(
            'lidar_self_filter_sector_range',
            default_value='0.55',
            description='Maximum self-reflection range in blocked sectors',
        ),
        DeclareLaunchArgument('laser_x', default_value='0.0'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.19'),
        DeclareLaunchArgument('laser_roll', default_value='0.0'),
        DeclareLaunchArgument('laser_pitch', default_value='0.0'),
        DeclareLaunchArgument('laser_yaw', default_value='3.141592653589793'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz_config),
        OpaqueFunction(function=_validate_serial_devices),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(drive_launch_file),
            condition=IfCondition(start_micro_ros_agent),
            launch_arguments={
                'serial_device': drive_serial_device,
                'baudrate': drive_baudrate,
            }.items(),
        ),
        GroupAction(
            condition=IfCondition(start_rplidar),
            actions=[
                SetRemap(src='scan', dst='scan_raw'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(rplidar_launch_file),
                    launch_arguments={
                        'channel_type': 'serial',
                        'serial_port': lidar_serial_port,
                        'serial_baudrate': lidar_serial_baudrate,
                        'frame_id': 'laser',
                        'inverted': lidar_inverted,
                        'angle_compensate': lidar_angle_compensate,
                    }.items(),
                ),
            ],
        ),
        Node(
            condition=IfCondition(start_rplidar),
            package='navigation',
            executable='scan_self_filter',
            name='scan_self_filter',
            parameters=[{
                'input_topic': '/scan_raw',
                'output_topic': '/scan',
                'minimum_range': lidar_self_filter_radius,
                'blocked_sector_range': lidar_self_filter_sector_range,
            }],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': Command([
                    'xacro ', description_path,
                    ' laser_x:=', laser_x,
                    ' laser_y:=', laser_y,
                    ' laser_z:=', laser_z,
                    ' laser_roll:=', laser_roll,
                    ' laser_pitch:=', laser_pitch,
                    ' laser_yaw:=', laser_yaw,
                ]),
            }],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch_file),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params_file,
            }.items(),
        ),
        Node(
            condition=IfCondition(start_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
