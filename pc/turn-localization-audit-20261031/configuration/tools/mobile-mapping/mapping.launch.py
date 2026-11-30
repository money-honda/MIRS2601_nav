from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path

def generate_launch_description():
    geometry=[DeclareLaunchArgument(k,description='Measured LiDAR offset from crawler contact-center, metres') for k in ('laser_x','laser_y','laser_z')]
    return LaunchDescription(geometry+[
        DeclareLaunchArgument('laser_yaw',default_value='3.141592653589793',description='Radians; provisional pi from front-box test'),
        Node(package='tf2_ros',executable='static_transform_publisher',name='measured_base_to_laser',arguments=['--x',LaunchConfiguration('laser_x'),'--y',LaunchConfiguration('laser_y'),'--z',LaunchConfiguration('laser_z'),'--yaw',LaunchConfiguration('laser_yaw'),'--pitch','0','--roll','0','--frame-id','base_link','--child-frame-id','laser']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('slam_toolbox'))/'launch'/'online_async_launch.py')),launch_arguments={'slam_params_file':str(Path(__file__).with_name('params-lidar-pose-20261013.yaml')),'use_sim_time':'false'}.items()),
    ])
