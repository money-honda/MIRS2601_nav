import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('navigation')

    use_rviz = LaunchConfiguration('use_rviz')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')
    autostart_goal = LaunchConfiguration('autostart_goal')
    goal_delay_sec = LaunchConfiguration('goal_delay_sec')
    log_level = LaunchConfiguration('log_level')

    nav2_launch_file = os.path.join(
        package_dir,
        'launch',
        'nav2_minimal.launch.py',
    )
    rviz_config_file = os.path.join(
        package_dir,
        'rviz',
        'virtual_nav.rviz',
    )
    demo_waypoints_file = os.path.join(
        package_dir,
        'config',
        'virtual_demo_waypoints.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Start RViz2 with the virtual navigation layout',
        ),
        DeclareLaunchArgument(
            'initial_x',
            default_value='0.5',
            description='Initial virtual robot x position in map/odom',
        ),
        DeclareLaunchArgument(
            'initial_y',
            default_value='0.5',
            description='Initial virtual robot y position in map/odom',
        ),
        DeclareLaunchArgument(
            'initial_yaw',
            default_value='0.0',
            description='Initial virtual robot yaw in radians',
        ),
        DeclareLaunchArgument(
            'autostart_goal',
            default_value='false',
            description='Automatically send a demo NavigateToPose goal',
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
            package='navigation',
            executable='virtual_mirs_robot',
            name='virtual_mirs_robot',
            output='screen',
            parameters=[{
                'initial_x': initial_x,
                'initial_y': initial_y,
                'initial_yaw': initial_yaw,
            }],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'publish_fake_map_tf': 'true',
                'publish_fake_odom_tf': 'false',
                'amcl_tf_broadcast': 'false',
                'use_sim_time': 'false',
                'log_level': log_level,
            }.items(),
        ),
        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file],
        ),
        TimerAction(
            period=goal_delay_sec,
            actions=[
                Node(
                    condition=IfCondition(autostart_goal),
                    package='navigation',
                    executable='mirs_patrol',
                    name='virtual_demo_goal_sender',
                    output='screen',
                    parameters=[demo_waypoints_file],
                    arguments=['--ros-args', '--log-level', log_level],
                ),
            ],
        ),
    ])
