import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    navigation_dir = get_package_share_directory('navigation')
    control_dir = get_package_share_directory('MIRS2601_robot_control')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    serial_device = LaunchConfiguration('serial_device')
    baudrate = LaunchConfiguration('baudrate')
    start_micro_ros_agent = LaunchConfiguration('start_micro_ros_agent')
    start_dummy_lidar = LaunchConfiguration('start_dummy_lidar')
    virtual_obstacles = LaunchConfiguration('virtual_obstacles')
    cmd_vel_output_topic = LaunchConfiguration('cmd_vel_output_topic')
    publish_fake_map_tf = LaunchConfiguration('publish_fake_map_tf')
    amcl_tf_broadcast = LaunchConfiguration('amcl_tf_broadcast')
    amcl_set_initial_pose = LaunchConfiguration('amcl_set_initial_pose')
    amcl_initial_pose_x = LaunchConfiguration('amcl_initial_pose_x')
    amcl_initial_pose_y = LaunchConfiguration('amcl_initial_pose_y')
    amcl_initial_pose_yaw = LaunchConfiguration('amcl_initial_pose_yaw')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_roll = LaunchConfiguration('laser_roll')
    laser_pitch = LaunchConfiguration('laser_pitch')
    laser_yaw = LaunchConfiguration('laser_yaw')
    log_level = LaunchConfiguration('log_level')

    nav2_launch_file = os.path.join(
        navigation_dir,
        'launch',
        'nav2_minimal.launch.py',
    )
    real_drive_launch_file = os.path.join(
        control_dir,
        'launch',
        'real_drive_micro_ros.launch.py',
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
        DeclareLaunchArgument(
            'map',
            default_value=default_map_file,
            description='Full path to the map yaml file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to the Nav2 parameter file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate Nav2 lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'serial_device',
            default_value='/dev/ttyUSB0',
            description='Serial device connected to the drive ESP32',
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='micro-ROS serial baudrate',
        ),
        DeclareLaunchArgument(
            'start_micro_ros_agent',
            default_value='true',
            description='Start the serial micro-ROS Agent',
        ),
        DeclareLaunchArgument(
            'start_dummy_lidar',
            default_value='true',
            description='Publish a map-based dummy /scan for dry-run testing',
        ),
        DeclareLaunchArgument(
            'virtual_obstacles',
            default_value='',
            description='Optional dummy LiDAR obstacle definitions',
        ),
        DeclareLaunchArgument(
            'cmd_vel_output_topic',
            default_value='/cmd_vel_nav_test',
            description='Nav2 output topic; use /cmd_vel only when motion is intended',
        ),
        DeclareLaunchArgument(
            'publish_fake_map_tf',
            default_value='true',
            description='Publish map->odom for dry-run testing without localization',
        ),
        DeclareLaunchArgument(
            'amcl_tf_broadcast',
            default_value='false',
            description='Let AMCL publish map->odom when real localization is used',
        ),
        DeclareLaunchArgument(
            'amcl_set_initial_pose',
            default_value='false',
            description='Initialize AMCL from launch parameters',
        ),
        DeclareLaunchArgument('amcl_initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('amcl_initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('amcl_initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'laser_x',
            default_value='0.0',
            description='LiDAR x offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_y',
            default_value='0.0',
            description='LiDAR y offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_z',
            default_value='0.19',
            description='LiDAR z offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_roll',
            default_value='0.0',
            description='LiDAR roll offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'laser_pitch',
            default_value='0.0',
            description='LiDAR pitch offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'laser_yaw',
            default_value='3.141592653589793',
            description='LiDAR yaw offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(real_drive_launch_file),
            condition=IfCondition(start_micro_ros_agent),
            launch_arguments={
                'serial_device': serial_device,
                'baudrate': baudrate,
            }.items(),
        ),
        Node(
            condition=IfCondition(start_dummy_lidar),
            package='navigation',
            executable='dummy_lidar',
            name='dummy_lidar',
            output='screen',
            parameters=[{
                'scan_topic': 'scan',
                'frame_id': 'laser',
                'map': map_file,
                'virtual_obstacles': virtual_obstacles,
            }],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'odom_topic': '/odom',
                'cmd_vel_output_topic': cmd_vel_output_topic,
                'start_robot_state_publisher': 'true',
                'publish_fake_map_tf': publish_fake_map_tf,
                'publish_fake_odom_tf': 'false',
                'amcl_tf_broadcast': amcl_tf_broadcast,
                'amcl_set_initial_pose': amcl_set_initial_pose,
                'amcl_initial_pose_x': amcl_initial_pose_x,
                'amcl_initial_pose_y': amcl_initial_pose_y,
                'amcl_initial_pose_yaw': amcl_initial_pose_yaw,
                'laser_x': laser_x,
                'laser_y': laser_y,
                'laser_z': laser_z,
                'laser_roll': laser_roll,
                'laser_pitch': laser_pitch,
                'laser_yaw': laser_yaw,
                'log_level': log_level,
            }.items(),
        ),
    ])
