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
    action_name = LaunchConfiguration('action_name')
    fake_result = LaunchConfiguration('fake_result')
    fake_delay_sec = LaunchConfiguration('fake_delay_sec')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to patrol waypoint parameter file',
        ),
        DeclareLaunchArgument(
            'action_name',
            default_value='navigate_to_pose',
            description='NavigateToPose action name used by patrol and fake server',
        ),
        DeclareLaunchArgument(
            'fake_result',
            default_value='succeed',
            description='Fake action result: succeed or abort',
        ),
        DeclareLaunchArgument(
            'fake_delay_sec',
            default_value='0.2',
            description='Seconds before fake action server finishes each goal',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
        ),
        Node(
            package='navigation',
            executable='fake_navigate_to_pose',
            name='fake_navigate_to_pose',
            output='screen',
            parameters=[{
                'action_name': action_name,
                'result': fake_result,
                'delay_sec': fake_delay_sec,
            }],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        Node(
            package='navigation',
            executable='mirs_patrol',
            name='mirs_patrol',
            output='screen',
            parameters=[
                params_file,
                {'action_name': action_name},
            ],
            arguments=['--ros-args', '--log-level', log_level],
        ),
    ])
