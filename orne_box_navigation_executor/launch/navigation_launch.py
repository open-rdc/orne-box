import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable,GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration,PythonExpression
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    # bringup_dir = get_package_share_directory('nav2_bringup')
    pkg_dir = get_package_share_directory('orne_box_navigation_executor')
    config_dir = os.path.join(pkg_dir, 'config')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    default_bt_xml_filename = LaunchConfiguration('default_bt_xml_filename')
    map_subscribe_transient_local = LaunchConfiguration('map_subscribe_transient_local')
    costmap = LaunchConfiguration('costmap')
    # BinaryFilter mask (*.yaml). Empty: BinaryFilter servers are not launched and the
    # binary state stays at default_state (stop zone off, obstacle layers on).
    binary_mask = LaunchConfiguration('binary_mask')
    use_binary_filter = PythonExpression(["'", binary_mask, "' != ''"])
    # SpeedFilter mask (*.yaml). Empty: SpeedFilter servers are not launched (no speed limit).
    speed_mask = LaunchConfiguration('speed_mask')
    use_speed_filter = PythonExpression(["'", speed_mask, "' != ''"])

    lifecycle_nodes = ['controller_server',
                       'smoother_server',
                       'planner_server',
                    #    'recoveries_server',
                       'behavior_server',
                       'bt_navigator',
                       'velocity_smoother',
                       'collision_monitor',
                       'map_server_for_costmap']

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'default_bt_xml_filename': default_bt_xml_filename,
        'default_nav_to_pose_bt_xml': default_bt_xml_filename,
        'default_nav_through_poses_bt_xml': default_bt_xml_filename,
        'autostart': autostart,
        'map_subscribe_transient_local': map_subscribe_transient_local}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)
    
    # configured_params = RewrittenYaml(
    #         source_file=params_file,
    #         root_key=namespace,
    #         param_rewrites=param_substitutions,
    #         convert_types=True)

    return LaunchDescription([
        # Set env var to print messages to stdout immediately
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Top-level namespace'),

        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (Gazebo) clock if true'),

        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(config_dir, 'params', 'nav2_params.yaml'),
            description='Full path to the ROS2 parameters file to use'),

        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically startup the nav2 stack'),

        DeclareLaunchArgument(
            'use_composition', default_value='False',
            description='Use composed bringup if True'),
        
        DeclareLaunchArgument(
            'container_name', default_value='nav2_container',
            description='the name of conatiner that nodes will load in if use composition'),

        DeclareLaunchArgument(
            'use_respawn', default_value='False',
            description='Whether to respawn if a node crashes. Applied when composition is disabled.'),

        DeclareLaunchArgument(
            'default_bt_xml_filename',
            default_value=os.path.join(
                get_package_share_directory('nav2_bt_navigator'),
                'behavior_trees', 'navigate_w_replanning_and_recovery.xml'),
            description='Full path to the behavior tree xml file to use'),

        DeclareLaunchArgument(
            'map_subscribe_transient_local', default_value='false',
            description='Whether to set the map subscriber QoS to transient local'),

        DeclareLaunchArgument(
            'speed_mask', default_value='',
            description='Full path to SpeedFilter mask yaml (speed limit areas). Empty: SpeedFilter is not used'),

        DeclareLaunchArgument(
            'binary_mask', default_value='',
            description='Full path to BinaryFilter mask yaml (stop zone on / obstacle layer off). '
                        'Empty: BinaryFilter is not used'),

        GroupAction(
            condition=UnlessCondition(use_composition),
            actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav'), ('odom', 'odometry/filtered')]),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            # Node(
            #     package='nav2_recoveries',
            #     executable='recoveries_server',
            #     name='recoveries_server',
            #     output='screen',
            #     parameters=[configured_params],
            #     remappings=remappings),

            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings + [('odom', 'odometry/filtered')]),

            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings +
                        [('cmd_vel', 'cmd_vel_nav')]),
            # velocity_smoother(cmd_vel_smoothed) -> collision_monitor -> cmd_vel
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': lifecycle_nodes}]),
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server_for_costmap',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time,
                             'yaml_filename': costmap,
                             'map_subscribe_transient_local': map_subscribe_transient_local}],
                remappings=[('map', 'map_for_costmap')]),
            ]
        ),

        LoadComposableNodes(
            condition=IfCondition(use_composition),
            target_container=container_name_full,
            composable_node_descriptions=[
                ComposableNode(
                    package='nav2_controller',
                    plugin='nav2_controller::ControllerServer',
                    name='controller_server',
                    parameters=[configured_params],
                    remappings=remappings + [('cmd_vel', 'cmd_vel_nav'), ('odom', 'odometry/filtered')]),
                ComposableNode(
                    package='nav2_smoother',
                    plugin='nav2_smoother::SmootherServer',
                    name='smoother_server',
                    parameters=[configured_params],
                    remappings=remappings),
                ComposableNode(
                    package='nav2_planner',
                    plugin='nav2_planner::PlannerServer',
                    name='planner_server',
                    parameters=[configured_params],
                    remappings=remappings),
                ComposableNode(
                    package='nav2_behaviors',
                    plugin='behavior_server::BehaviorServer',
                    name='behavior_server',
                    parameters=[configured_params],
                    remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
                ComposableNode(
                    package='nav2_bt_navigator',
                    plugin='nav2_bt_navigator::BtNavigator',
                    name='bt_navigator',
                    parameters=[configured_params],
                    remappings=remappings + [('odom', 'odometry/filtered')]),
                ComposableNode(
                    package='nav2_velocity_smoother',
                    plugin='nav2_velocity_smoother::VelocitySmoother',
                    name='velocity_smoother',
                    parameters=[configured_params],
                    remappings=remappings +
                            [('cmd_vel', 'cmd_vel_nav')]),
                ComposableNode(
                    package='nav2_collision_monitor',
                    plugin='nav2_collision_monitor::CollisionMonitor',
                    name='collision_monitor',
                    parameters=[configured_params],
                    remappings=remappings),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager_navigation',
                    parameters=[{'use_sim_time': use_sim_time,
                                'autostart': autostart,
                                'node_names': lifecycle_nodes}]),
                ComposableNode(
                    package='nav2_map_server',
                    plugin='nav2_map_server::MapServer',
                    name='map_server_for_costmap',
                    parameters=[{'use_sim_time': use_sim_time,
                                'yaml_filename': costmap,
                                'map_subscribe_transient_local': map_subscribe_transient_local}],
                    remappings=[('map', 'map_for_costmap')]),
            ],
        ),

        Node(
            package='wait_zone_scan_filter',
            executable='wait_zone_scan_filter',
            name='wait_zone_scan_filter',
            output='screen',
            respawn=use_respawn,
            respawn_delay=2.0,
            parameters=[configured_params],
            remappings=remappings),

        # BinaryFilter: mask + filter info servers.
        # Separate lifecycle manager so that a missing mask does not block the nav2 stack.
        GroupAction(
            condition=IfCondition(use_binary_filter),
            actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='binary_filter_mask_server',
                output='screen',
                parameters=[configured_params, {'yaml_filename': binary_mask}],
                remappings=remappings),
            Node(
                package='nav2_map_server',
                executable='costmap_filter_info_server',
                name='binary_costmap_filter_info_server',
                output='screen',
                parameters=[configured_params],
                remappings=remappings),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_binary_filter',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': ['binary_filter_mask_server',
                                            'binary_costmap_filter_info_server']}]),
            ]
        ),

        # SpeedFilter: mask + filter info servers (same structure as the BinaryFilter).
        GroupAction(
            condition=IfCondition(use_speed_filter),
            actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='speed_filter_mask_server',
                output='screen',
                parameters=[configured_params, {'yaml_filename': speed_mask}],
                remappings=remappings),
            Node(
                package='nav2_map_server',
                executable='costmap_filter_info_server',
                name='speed_costmap_filter_info_server',
                output='screen',
                parameters=[configured_params],
                remappings=remappings),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_speed_filter',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': ['speed_filter_mask_server',
                                            'speed_costmap_filter_info_server']}]),
            ]
        ),
    ])
