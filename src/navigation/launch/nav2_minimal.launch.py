import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_dir = get_package_share_directory('navigation')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    publish_fake_odom_tf = LaunchConfiguration('publish_fake_odom_tf')
    publish_fake_map_tf = LaunchConfiguration('publish_fake_map_tf')
    amcl_tf_broadcast = LaunchConfiguration('amcl_tf_broadcast')
    amcl_set_initial_pose = LaunchConfiguration('amcl_set_initial_pose')
    amcl_initial_pose_x = LaunchConfiguration('amcl_initial_pose_x')
    amcl_initial_pose_y = LaunchConfiguration('amcl_initial_pose_y')
    amcl_initial_pose_yaw = LaunchConfiguration('amcl_initial_pose_yaw')
    log_level = LaunchConfiguration('log_level')
    odom_topic = LaunchConfiguration('odom_topic')
    cmd_vel_output_topic = LaunchConfiguration('cmd_vel_output_topic')
    start_robot_state_publisher = LaunchConfiguration('start_robot_state_publisher')
    start_localization = LaunchConfiguration('start_localization')
    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_roll = LaunchConfiguration('laser_roll')
    laser_pitch = LaunchConfiguration('laser_pitch')
    laser_yaw = LaunchConfiguration('laser_yaw')

    description_path = os.path.join(
        package_dir,
        'urdf',
        'mirs_crawler.xacro'
    )

    default_map_file = os.path.join(
        package_dir,
        'maps',
        'empty_maps.yaml'
    )

    default_params_file = os.path.join(
        package_dir,
        'config',
        'nav2_params.yaml'
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time,
                'yaml_filename': map_file,
                'tf_broadcast': amcl_tf_broadcast,
                'odom_topic': odom_topic,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [
        ('/tf', 'tf'),
        ('/tf_static', 'tf_static'),
    ]

    localization_nodes = [
        'map_server',
        'amcl',
    ]

    navigation_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    launch_arguments = [
        DeclareLaunchArgument(
            'map',
            default_value=default_map_file,
            description='Full path to map yaml file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to Nav2 parameter file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from simulation',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic used by Nav2',
        ),
        DeclareLaunchArgument(
            'cmd_vel_output_topic',
            default_value='cmd_vel',
            description='Final velocity command topic published by Nav2',
        ),
        DeclareLaunchArgument(
            'start_robot_state_publisher',
            default_value='true',
            description='Start the built-in robot_state_publisher',
        ),
        DeclareLaunchArgument(
            'start_localization',
            default_value='true',
            description='Start map_server and AMCL for saved-map localization',
        ),
        DeclareLaunchArgument(
            'laser_x',
            default_value='0.0',
            description='LiDAR x offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_y',
            default_value='0.0',
            description='LiDAR y offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_z',
            default_value='0.19',
            description='LiDAR z offset from base_link in metres',
        ),
        DeclareLaunchArgument(
            'laser_roll',
            default_value='0.0',
            description='LiDAR roll offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'laser_pitch',
            default_value='0.0',
            description='LiDAR pitch offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'laser_yaw',
            default_value='3.141592653589793',
            description='LiDAR yaw offset from base_link in radians',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically transition Nav2 lifecycle nodes to active',
        ),
        DeclareLaunchArgument(
            'publish_fake_odom_tf',
            default_value='false',
            description='Publish a static odom->base_link transform for launch-only checks',
        ),
        DeclareLaunchArgument(
            'publish_fake_map_tf',
            default_value='false',
            description='Publish a static map->odom transform for launch-only checks',
        ),
        DeclareLaunchArgument(
            'amcl_tf_broadcast',
            default_value='true',
            description='Let AMCL publish map->odom transform',
        ),
        DeclareLaunchArgument(
            'amcl_set_initial_pose',
            default_value='false',
            description='Initialize AMCL from launch parameters',
        ),
        DeclareLaunchArgument('amcl_initial_pose_x', default_value='0.0'),
        DeclareLaunchArgument('amcl_initial_pose_y', default_value='0.0'),
        DeclareLaunchArgument('amcl_initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='ROS log level',
        ),
    ]

    nodes = list(launch_arguments)

    if os.path.exists(description_path):
        nodes.append(Node(
            condition=IfCondition(start_robot_state_publisher),
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': Command([
                    'xacro ', description_path,
                    ' laser_x:=', laser_x,
                    ' laser_y:=', laser_y,
                    ' laser_z:=', laser_z,
                    ' laser_roll:=', laser_roll,
                    ' laser_pitch:=', laser_pitch,
                    ' laser_yaw:=', laser_yaw,
                ]),
            }],
            output='screen'
        ))

    nodes.append(Node(
        condition=IfCondition(publish_fake_map_tf),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fake_map_to_odom',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
    ))

    nodes.append(Node(
        condition=IfCondition(publish_fake_odom_tf),
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fake_odom_to_base_link',
        arguments=[
            '--x', '0',
            '--y', '0',
            '--z', '0',
            '--roll', '0',
            '--pitch', '0',
            '--yaw', '0',
            '--frame-id', 'odom',
            '--child-frame-id', 'base_link',
        ],
    ))

    nodes.append(Node(
        condition=IfCondition(start_localization),
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        condition=IfCondition(start_localization),
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            configured_params,
            {
                'set_initial_pose': amcl_set_initial_pose,
                'initial_pose.x': amcl_initial_pose_x,
                'initial_pose.y': amcl_initial_pose_y,
                'initial_pose.yaw': amcl_initial_pose_yaw,
            },
        ],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
    ))

    nodes.append(Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
    ))

    nodes.append(Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
    ))

    nodes.append(Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[configured_params],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings + [
            ('cmd_vel', 'cmd_vel_nav'),
            ('cmd_vel_smoothed', cmd_vel_output_topic),
        ],
    ))

    nodes.append(TimerAction(
        period=3.0,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': navigation_nodes,
                }],
                remappings=remappings,
            ),
        ],
    ))

    nodes.append(Node(
        condition=IfCondition(start_localization),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        arguments=['--ros-args', '--log-level', log_level],
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': localization_nodes,
        }],
        remappings=remappings,
    ))

    return LaunchDescription(nodes)
