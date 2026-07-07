import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('MIRS2601_robot_control')
    urdf_file = os.path.join(pkg_share, 'urdf', 'test_robot.urdf.xacro')
    config_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    diff_drive_params_file = os.path.join(pkg_share, 'config', 'diff_drive_controller.yaml')

    # 1. ロボットモデルの配信
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', urdf_file])}]
    )

    # 2. コントローラマネージャ (Gazeboの代わりになる脳の本体)
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': Command(['xacro ', urdf_file])}, config_file],
        output='screen'
    )

    # 3. 状態配信コントローラの起動
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )

    # 4. 差動駆動コントローラの起動
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller', '--param-file', diff_drive_params_file],
    )

    # 5. RViz2の起動
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen'
    )

    # 6. スライダー(rqt_robot_steering)の起動とトピック名の自動変換
    rqt_steering_node = Node(
        package='rqt_robot_steering',
        executable='rqt_robot_steering',
        remappings=[
            ('/cmd_vel', '/controller_manager/cmd_vel_unstamped')
        ]
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster,
        diff_drive_controller,
        rviz_node,
        rqt_steering_node
    ])
