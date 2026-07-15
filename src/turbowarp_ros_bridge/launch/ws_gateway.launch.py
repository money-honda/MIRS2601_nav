from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='WebSocket bind host',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8765',
            description='WebSocket bind port',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
        ),
        Node(
            package='turbowarp_ros_bridge',
            executable='ws_gateway.py',
            name='turbowarp_ws_gateway',
            output='screen',
            parameters=[{
                'host': host,
                'port': port,
                'incoming_topic_name': '/turbowarp/incoming',
                'outgoing_topic_name': '/turbowarp/outgoing',
            }],
            arguments=['--ros-args', '--log-level', log_level],
        ),
        Node(
            package='turbowarp_ros_bridge',
            executable='turbowarp_command_node.py',
            name='turbowarp_command_node',
            output='screen',
            parameters=[{
                'incoming_topic_name': '/turbowarp/incoming',
                'outgoing_topic_name': '/turbowarp/outgoing',
                'cmd_vel_topic_name': '/cmd_vel',
                'navigate_action_name': 'navigate_to_pose',
                'frame_id': 'map',
                'move_publish_period_sec': 0.1,
                'default_move_duration_sec': 0.2,
                'x_to_linear_scale': 0.003,
                'r_to_angular_scale': 0.01,
            }],
            arguments=['--ros-args', '--log-level', log_level],
        ),
    ])
