from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_device = LaunchConfiguration('serial_device')
    baudrate = LaunchConfiguration('baudrate')

    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', serial_device, '-b', baudrate],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_device',
            default_value='/dev/ttyUSB0',
            description='Serial device connected to the micro-ROS Arduino board.',
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='Serial baudrate used by the micro-ROS transport.',
        ),
        micro_ros_agent,
    ])
