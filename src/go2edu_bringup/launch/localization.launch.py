import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_mapping = get_package_share_directory('go2edu_mapping')

    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_mode',
            default_value='amcl',
            description='Localization backend: amcl or slam_toolbox',
        ),
        DeclareLaunchArgument('map', default_value='', description='Full path to saved map .yaml'),
        DeclareLaunchArgument('posegraph', default_value='', description='Optional .posegraph path'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('autostart', default_value='true', description='Autostart lifecycle nodes'),
        DeclareLaunchArgument('launch_map_server', default_value='true', description='Serve /map in slam_toolbox mode'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_mapping, 'launch', 'localization.launch.py')
            ),
            launch_arguments={
                'localization_mode': LaunchConfiguration('localization_mode'),
                'map': LaunchConfiguration('map'),
                'posegraph': LaunchConfiguration('posegraph'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': LaunchConfiguration('autostart'),
                'launch_map_server': LaunchConfiguration('launch_map_server'),
            }.items(),
        ),
    ])
