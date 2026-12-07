import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _launch_setup(context, *args, **kwargs):
    pkg_nav = get_package_share_directory('go2edu_navigation')
    pkg_mapping = get_package_share_directory('go2edu_mapping')

    planner = LaunchConfiguration('planner').perform(context).strip().lower()
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    localization_mode = LaunchConfiguration('localization_mode').perform(context).strip().lower()
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    posegraph = LaunchConfiguration('posegraph').perform(context).strip()
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = use_sim_time_str == 'true'
    autostart_str = LaunchConfiguration('autostart').perform(context).strip().lower()
    autostart = autostart_str == 'true'
    launch_localization = LaunchConfiguration('launch_localization').perform(context).strip().lower() == 'true'
    log_level = LaunchConfiguration('log_level').perform(context).strip()
    bt_xml_arg = LaunchConfiguration('bt_xml').perform(context).strip()

    controller_map = {
        'mppi_omni': os.path.join(pkg_nav, 'config', 'nav2_mppi_omni.yaml'),
        'mppi_diff': os.path.join(pkg_nav, 'config', 'nav2_mppi_diff.yaml'),
        'rpp': os.path.join(pkg_nav, 'config', 'nav2_rpp.yaml'),
    }
    if controller not in controller_map:
        raise RuntimeError(
            f"Unsupported controller '{controller}'. Expected one of: {list(controller_map.keys())}"
        )

    planner_map = {
        'navfn': os.path.join(pkg_nav, 'config', 'nav2_navfn_override.yaml'),
        'smac2d': os.path.join(pkg_nav, 'config', 'nav2_smac2d_override.yaml'),
    }
    if planner not in planner_map:
        raise RuntimeError(
            f"Unsupported planner '{planner}'. Expected one of: {list(planner_map.keys())}"
        )

    if localization_mode not in ('amcl', 'slam_toolbox'):
        raise RuntimeError(
            f"Unsupported localization_mode '{localization_mode}'. Expected 'amcl' or 'slam_toolbox'."
        )

    bt_to_pose_xml = bt_xml_arg or os.path.join(pkg_nav, 'behavior_trees', 'continuous_nav_bt.xml')
    bt_thru_poses_xml = os.path.join(pkg_nav, 'behavior_trees', 'continuous_nav_through_poses_bt.xml')

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=controller_map[controller],
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time_str,
                'default_nav_to_pose_bt_xml': bt_to_pose_xml,
                'default_nav_through_poses_bt_xml': bt_thru_poses_xml,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    configured_planner_override = ParameterFile(
        RewrittenYaml(
            source_file=planner_map[planner],
            root_key='',
            param_rewrites={
                'use_sim_time': use_sim_time_str,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    actions = [SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')]

    if launch_localization:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_mapping, 'launch', 'localization.launch.py')
                ),
                launch_arguments={
                    'localization_mode': localization_mode,
                    'map': map_yaml,
                    'posegraph': posegraph,
                    'use_sim_time': use_sim_time_str,
                    'autostart': autostart_str,
                }.items(),
            )
        )

    actions.extend([
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params, configured_planner_override],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel_smoothed'),
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='go2edu_navigation',
            executable='dynamic_obstacle_costmap_bridge.py',
            name='dynamic_obstacle_costmap_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': lifecycle_nodes},
            ],
        ),
    ])

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'planner',
            default_value='smac2d',
            description='Global planner plugin: navfn or smac2d',
        ),
        DeclareLaunchArgument(
            'controller',
            default_value='mppi_omni',
            description='Local controller plugin: mppi_omni, mppi_diff, or rpp',
        ),
        DeclareLaunchArgument(
            'localization_mode',
            default_value='amcl',
            description='Localization backend: amcl or slam_toolbox',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to saved map .yaml file',
        ),
        DeclareLaunchArgument(
            'posegraph',
            default_value='',
            description='Optional .posegraph path for slam_toolbox localization',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate Nav2 lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'launch_localization',
            default_value='true',
            description='Launch localization alongside Nav2 stack',
        ),
        DeclareLaunchArgument(
            'bt_xml',
            default_value='',
            description='Optional override path for NavigateToPose BT XML',
        ),
        DeclareLaunchArgument(
            'log_level',
            default_value='info',
            description='Nav2 ROS log level',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
