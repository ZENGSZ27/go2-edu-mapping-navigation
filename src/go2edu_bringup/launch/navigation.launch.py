import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_nav = get_package_share_directory('go2edu_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='smac2d', description='navfn or smac2d'),
        DeclareLaunchArgument('controller', default_value='mppi_omni', description='mppi_omni, mppi_diff, or rpp'),
        DeclareLaunchArgument('localization_mode', default_value='amcl', description='amcl or slam_toolbox'),
        DeclareLaunchArgument('map', default_value='', description='Full path to saved map .yaml'),
        DeclareLaunchArgument('posegraph', default_value='', description='Optional .posegraph path'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('autostart', default_value='true', description='Autostart lifecycle nodes'),
        DeclareLaunchArgument('launch_localization', default_value='true', description='Launch localization'),
        DeclareLaunchArgument('bt_xml', default_value='', description='Optional BT XML path override'),
        DeclareLaunchArgument('log_level', default_value='info', description='Nav2 log level'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav, 'launch', 'navigation.launch.py')
            ),
            launch_arguments={
                'planner': LaunchConfiguration('planner'),
                'controller': LaunchConfiguration('controller'),
                'localization_mode': LaunchConfiguration('localization_mode'),
                'map': LaunchConfiguration('map'),
                'posegraph': LaunchConfiguration('posegraph'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': LaunchConfiguration('autostart'),
                'launch_localization': LaunchConfiguration('launch_localization'),
                'bt_xml': LaunchConfiguration('bt_xml'),
                'log_level': LaunchConfiguration('log_level'),
            }.items(),
        ),
    ])
