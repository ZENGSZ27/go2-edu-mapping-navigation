import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_mapping = get_package_share_directory('go2edu_mapping')
    pkg_desc = get_package_share_directory('go2edu_description')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() == 'true'
    slam_params_file = LaunchConfiguration('slam_params_file').perform(context).strip()
    rviz_flag = LaunchConfiguration('rviz').perform(context).strip().lower() == 'true'

    if not slam_params_file:
        slam_params_file = os.path.join(pkg_mapping, 'config', 'slam_toolbox_mapping.yaml')

    actions = [
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                slam_params_file,
                {'use_sim_time': use_sim_time},
            ],
        )
    ]

    if rviz_flag:
        rviz_config = os.path.join(pkg_desc, 'config', 'rviz_config.rviz')
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config],
                output='screen',
                additional_env={
                    'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA',
                    'GALLIUM_DRIVER': 'd3d12',
                    'QT_X11_NO_MITSHM': '1',
                },
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    return actions


def generate_launch_description():
    pkg_mapping = get_package_share_directory('go2edu_mapping')
    default_params = os.path.join(pkg_mapping, 'config', 'slam_toolbox_mapping.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_params,
            description='Path to slam_toolbox mapping parameter YAML',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
