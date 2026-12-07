import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_mapping = get_package_share_directory('go2edu_mapping')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_mapping, 'config', 'slam_toolbox_mapping.yaml'),
            description='Path to slam_toolbox mapping parameter YAML',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_mapping, 'launch', 'mapping.launch.py')
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
    ])
