"""Start a fresh map with the robot's initial front pointing along map +Y."""
from pathlib import Path
import math,sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from encoder_runtime import USE_ENCODERS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    names = ('laser_x', 'laser_y', 'laser_z', 'laser_yaw')
    arguments = [DeclareLaunchArgument(name, description='LiDAR offset in the robot body frame, metres')
                 for name in names[:3]]
    arguments.append(DeclareLaunchArgument('laser_yaw', default_value=str(math.pi),
                                          description='LiDAR yaw in the robot body frame, radians'))
    odometry = Node(package='mirs', executable='odometry_publisher', name='odometry_publisher',
             parameters=[{'wheel_radius': 0.04, 'wheel_base': 0.397,
                          'count_per_rev': 4096.0, 'initial_yaw': math.pi / 2}],
             output='screen') if USE_ENCODERS else None
    reference=ExecuteProcess(cmd=['python3',str(Path(__file__).resolve().parent.parent/'lidar_reference_frame.py')],output='screen')
    return LaunchDescription(arguments + [
        ExecuteProcess(cmd=['python3', str(Path(__file__).resolve().parent.parent / 'dynamic_map.py')], output='screen'),
        reference,
        *([odometry] if odometry is not None else []),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name('mapping.launch.py'))),
            launch_arguments={name: LaunchConfiguration(name) for name in names}.items()),
    ])
