from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    # パス設定
    description_path = os.path.join(
        get_package_share_directory('navigation'),
        'urdf',   # もしURDFがあれば置く
        'mirs_crawler.xacro'
    )
    map_file = os.path.join(
        get_package_share_directory('navigation'),
        'maps',
        'empty_maps.yaml'
    )
    nav2_params_file = os.path.join(
        get_package_share_directory('navigation'),
        'config',
        'nav2_params.yaml'
    )

    nodes = []

    # robot_state_publisher / joint_state_publisher_gui は条件付き
    if os.path.exists(description_path):
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', description_path])}],
            output='screen'
        ))
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ))

    # map_server
    nodes.append(Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_file}, nav2_params_file]
    ))

    # AMCL
    nodes.append(Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{'use_sim_time': True}]
    ))

    # planner_server
    nodes.append(Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params_file]
    ))

    # static_transform_publisher
    nodes.append(Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_base_link',
        arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'map', '--child-frame-id', 'base_link']
    ))

    # lifecycle_manager
    nodes.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['planner_server','amcl','map_server']
        }]
    ))

    return LaunchDescription(nodes)