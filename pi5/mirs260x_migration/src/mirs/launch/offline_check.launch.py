import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg = get_package_share_directory('mirs')
    transforms = [Node(package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x','0','--y','0','--z','0','--yaw','0','--pitch','0','--roll','0',
                   '--frame-id',parent,'--child-frame-id',child])
        for parent,child in [('map','odom'),('odom','base_link'),('base_link','laser')]]
    # Stationary synthetic test only: no Agent or physical sensors.
    return LaunchDescription(transforms + [
        Node(package='mirs', executable='offline_fixture.py'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg,'launch','navigation_stack.launch.py')),
            launch_arguments={'localization':'false'}.items())
    ])
