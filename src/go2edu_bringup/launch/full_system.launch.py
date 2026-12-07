import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory('go2edu_bringup')
    mode = LaunchConfiguration('mode').perform(context).strip().lower()

    if mode not in ('sim', 'mapping', 'localization', 'navigation'):
        raise RuntimeError(
            f"Unsupported full_system mode '{mode}'. Expected sim, mapping, localization, or navigation."
        )

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_bringup, 'launch', 'simulation.launch.py')
            ),
            launch_arguments={
                'gui': LaunchConfiguration('gui').perform(context),
                'world': LaunchConfiguration('world').perform(context),
                'rviz': LaunchConfiguration('rviz').perform(context),
                'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                'sim_mode': LaunchConfiguration('sim_mode').perform(context),
                'backend': LaunchConfiguration('backend').perform(context),
                'x': LaunchConfiguration('x').perform(context),
                'y': LaunchConfiguration('y').perform(context),
                'z': LaunchConfiguration('z').perform(context),
                'yaw': LaunchConfiguration('yaw').perform(context),
                'dynamic_obstacles': LaunchConfiguration('dynamic_obstacles').perform(context),
                'phase_offset_sec': LaunchConfiguration('phase_offset_sec').perform(context),
                'enabled_obstacles': LaunchConfiguration('enabled_obstacles').perform(context),
                'odom_noise_enabled': LaunchConfiguration('odom_noise_enabled').perform(context),
                'launch_system_monitor': LaunchConfiguration('launch_system_monitor').perform(context),
            }.items(),
        )
    ]

    if mode == 'mapping':
        actions.append(
            TimerAction(
                period=4.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_bringup, 'launch', 'mapping.launch.py')
                        ),
                        launch_arguments={
                            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                            'rviz': 'false',
                        }.items(),
                    )
                ],
            )
        )
    elif mode == 'localization':
        actions.append(
            TimerAction(
                period=4.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_bringup, 'launch', 'localization.launch.py')
                        ),
                        launch_arguments={
                            'localization_mode': LaunchConfiguration('localization_mode').perform(context),
                            'map': LaunchConfiguration('map').perform(context),
                            'posegraph': LaunchConfiguration('posegraph').perform(context),
                            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                        }.items(),
                    )
                ],
            )
        )
    elif mode == 'navigation':
        actions.append(
            TimerAction(
                period=4.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_bringup, 'launch', 'navigation.launch.py')
                        ),
                        launch_arguments={
                            'planner': LaunchConfiguration('planner').perform(context),
                            'controller': LaunchConfiguration('controller').perform(context),
                            'localization_mode': LaunchConfiguration('localization_mode').perform(context),
                            'map': LaunchConfiguration('map').perform(context),
                            'posegraph': LaunchConfiguration('posegraph').perform(context),
                            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                            'launch_localization': 'true',
                        }.items(),
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='navigation',
            description='System mode: sim, mapping, localization, or navigation',
        ),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo GUI'),
        DeclareLaunchArgument('world', default_value='world_01_empty_room', description='Gazebo world'),
        DeclareLaunchArgument('rviz', default_value='false', description='Launch RViz2'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation clock'),
        DeclareLaunchArgument('sim_mode', default_value='quadruped', description='quadruped or kinematic'),
        DeclareLaunchArgument('backend', default_value='simulation', description='simulation'),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn X'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn Y'),
        DeclareLaunchArgument('z', default_value='0.28', description='Spawn Z'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw'),
        DeclareLaunchArgument('dynamic_obstacles', default_value='auto', description='auto, true, or false'),
        DeclareLaunchArgument('phase_offset_sec', default_value='0.0', description='Dynamic obstacle phase offset (s)'),
        DeclareLaunchArgument('enabled_obstacles', default_value='', description='Comma-separated dynamic obstacle names'),
        DeclareLaunchArgument('odom_noise_enabled', default_value='false', description='Enable odom noise & drift'),
        DeclareLaunchArgument('launch_system_monitor', default_value='true', description='Launch system_monitor'),
        DeclareLaunchArgument('planner', default_value='smac2d', description='navfn or smac2d'),
        DeclareLaunchArgument('controller', default_value='mppi_omni', description='mppi_omni, mppi_diff, or rpp'),
        DeclareLaunchArgument('localization_mode', default_value='amcl', description='amcl or slam_toolbox'),
        DeclareLaunchArgument('map', default_value='', description='Saved map .yaml path'),
        DeclareLaunchArgument('posegraph', default_value='', description='Saved .posegraph path'),
        OpaqueFunction(function=_launch_setup),
    ])
