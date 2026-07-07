import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    navigation_dir = get_package_share_directory('navigation')
    control_dir = get_package_share_directory('MIRS2601_robot_control')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    start_dummy_lidar = LaunchConfiguration('start_dummy_lidar')
    virtual_obstacles = LaunchConfiguration('virtual_obstacles')
    autostart_goal = LaunchConfiguration('autostart_goal')
    goal_delay_sec = LaunchConfiguration('goal_delay_sec')
    log_level = LaunchConfiguration('log_level')

    nav2_launch_file = os.path.join(
        navigation_dir,
        'launch',
        'nav2_minimal.launch.py',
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
    default_waypoints_file = os.path.join(
        navigation_dir,
        'config',
        'obstacle_demo_waypoints.yaml',
    )
    urdf_file = os.path.join(
        control_dir,
        'urdf',
        'test_robot.urdf.xacro',
    )
    controllers_file = os.path.join(
        control_dir,
        'config',
        'controllers.yaml',
    )
    diff_drive_params_file = os.path.join(
        control_dir,
        'config',
        'diff_drive_controller.yaml',
    )

    robot_description = {'robot_description': Command(['xacro ', urdf_file])}

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map_file,
            description='Full path to map yaml file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to Nav2 parameter file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from simulation',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically transition Nav2 lifecycle nodes to active',
        ),
        DeclareLaunchArgument(
            'start_dummy_lidar',
            default_value='true',
            description='Start a dummy /scan publisher for bench tests',
        ),
        DeclareLaunchArgument(
            'virtual_obstacles',
            default_value='rect:0.25,0.75,0.65,1.10',
            description='Semicolon-separated LiDAR-only obstacles: rect:x0,y0,x1,y1 or circle:x,y,r',
        ),
        DeclareLaunchArgument(
            'autostart_goal',
            default_value='false',
            description='Automatically send the obstacle demo NavigateToPose goal',
        ),
        DeclareLaunchArgument(
            'goal_delay_sec',
            default_value='8.0',
            description='Seconds to wait before sending the demo goal',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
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
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}, robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            name='controller_manager',
            output='screen',
            parameters=[robot_description, controllers_file],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['joint_state_broadcaster'],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['diff_drive_controller', '--param-file', diff_drive_params_file],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'odom_topic': '/controller_manager/odom',
                'cmd_vel_output_topic': '/controller_manager/cmd_vel_unstamped',
                'start_robot_state_publisher': 'false',
                'publish_fake_map_tf': 'true',
                'publish_fake_odom_tf': 'false',
                'amcl_tf_broadcast': 'false',
                'log_level': log_level,
            }.items(),
        ),
        TimerAction(
            period=goal_delay_sec,
            actions=[
                Node(
                    condition=IfCondition(autostart_goal),
                    package='navigation',
                    executable='mirs_patrol',
                    name='obstacle_demo_goal_sender',
                    output='screen',
                    parameters=[default_waypoints_file],
                    arguments=['--ros-args', '--log-level', log_level],
                ),
            ],
        ),
    ])
