import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'MIRS2601_robot_control'
    pkg_share = get_package_share_directory(pkg_name)
    
    # 先ほど作成したURDFファイルのパス
    urdf_file = os.path.join(pkg_share, 'urdf', 'test_robot.urdf.xacro')
    
    # 1. robot_state_publisher (ロボットのモデルとTFを配信)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', urdf_file])}]
    )
    
    # 2. joint_state_publisher_gui (GUIで車輪を動かすテストツール)
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui'
    )
    
    # 3. RViz2 (3D可視化ツール)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])