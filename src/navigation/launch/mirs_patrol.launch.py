import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('navigation')
    default_params_file = os.path.join(
        package_dir,
        'config',
        'patrol_waypoints.yaml',
    )

    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to patrol waypoint parameter file',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
        ),
        Node(
            package='navigation',
            executable='mirs_patrol',
            name='mirs_patrol',
            output='screen',
            parameters=[params_file],
            arguments=['--ros-args', '--log-level', log_level],
        ),
    ])
