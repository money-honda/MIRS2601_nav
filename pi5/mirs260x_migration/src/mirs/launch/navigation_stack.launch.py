import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('mirs')
    params = LaunchConfiguration('params_file')
    clock = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    localization = LaunchConfiguration('localization')
    nodes = []
    specs = [
        ('nav2_controller', 'controller_server'),
        ('nav2_smoother', 'smoother_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
    ]
    for package, name in specs:
        remaps = []
        if name in ['controller_server', 'behavior_server']:
            remaps = [('cmd_vel', 'cmd_vel_nav')]
        if name == 'velocity_smoother':
            remaps = [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]
        nodes.append(Node(package=package, executable=name, name=name,
            parameters=[params, {'use_sim_time': clock, 'enable_stamped_cmd_vel': False}],
            remappings=remaps, output='screen'))
    nodes.append(Node(package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[params, {'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': clock}],
        output='screen'))
    nodes.append(Node(package='nav2_amcl', executable='amcl', name='amcl',
        parameters=[params, {'use_sim_time': clock}], condition=IfCondition(localization), output='screen'))
    # Localization has its own lifecycle manager; offline fixture does not start AMCL.
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', parameters=[{'autostart': True, 'node_names': ['map_server']}]))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_amcl', parameters=[{'autostart': True, 'node_names': ['amcl']}],
        condition=IfCondition(localization)))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', parameters=[{'autostart': True,
        'node_names': [name for _, name in specs]}]))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(pkg, 'config', 'navigation', 'nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'rouka7.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('localization', default_value='true'),
    ] + nodes)
