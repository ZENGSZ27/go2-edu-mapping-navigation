import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_gazebo = get_package_share_directory('go2edu_gazebo')
    pkg_sim_control = get_package_share_directory('go2edu_sim_control')
    pkg_sensor = get_package_share_directory('go2edu_sensor_adapter')
    pkg_state = get_package_share_directory('go2edu_state_adapter')
    pkg_safety = get_package_share_directory('go2edu_safety')
    pkg_sport = get_package_share_directory('go2edu_sport_bridge')
    pkg_bringup = get_package_share_directory('go2edu_bringup')

    world = LaunchConfiguration('world').perform(context).strip()
    gui_str = LaunchConfiguration('gui').perform(context).strip().lower()
    rviz_str = LaunchConfiguration('rviz').perform(context).strip().lower()
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = use_sim_time_str == 'true'
    sim_mode = LaunchConfiguration('sim_mode').perform(context).strip().lower()
    backend = LaunchConfiguration('backend').perform(context).strip().lower()
    dynamic_obstacles = LaunchConfiguration('dynamic_obstacles').perform(context).strip().lower()
    launch_system_monitor = LaunchConfiguration('launch_system_monitor').perform(context).strip().lower() == 'true'

    if sim_mode not in ('quadruped', 'kinematic'):
        raise RuntimeError(f"Unsupported sim_mode '{sim_mode}'. Expected 'quadruped' or 'kinematic'.")
    if backend != 'simulation':
        raise RuntimeError(
            f"Unsupported backend '{backend}' in simulation.launch.py. Only 'simulation' is permitted."
        )

    actions = [
        # 1. Gazebo Classic + robot_state_publisher + spawn_entity + controllers
        #    (and dynamic_obstacle_manager when world matches world_05 / dynamic_obstacles:=auto)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': world,
                'gui': gui_str,
                'rviz': 'false',
                'use_sim_time': use_sim_time_str,
                'sim_mode': sim_mode,
                'x': LaunchConfiguration('x').perform(context),
                'y': LaunchConfiguration('y').perform(context),
                'z': LaunchConfiguration('z').perform(context),
                'yaw': LaunchConfiguration('yaw').perform(context),
                'dynamic_obstacles': dynamic_obstacles,
                'phase_offset_sec': LaunchConfiguration('phase_offset_sec').perform(context),
                'enabled_obstacles': LaunchConfiguration('enabled_obstacles').perform(context),
            }.items(),
        ),
    ]

    # 2. CHAMP quadruped controller + 50Hz go2edu_motion_adapter (or motion_adapter alone in kinematic mode)
    if sim_mode == 'quadruped':
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_sim_control, 'launch', 'champ_controller.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time_str,
                    'gazebo': 'true',
                    'publish_odom_tf': 'false',
                    'gazebo_ground_truth': 'true',
                    'launch_motion_adapter': 'true',
                }.items(),
            )
        )
    else:
        actions.append(
            Node(
                package='go2edu_sim_control',
                executable='go2edu_motion_adapter_node',
                name='go2edu_motion_adapter',
                output='screen',
                parameters=[
                    os.path.join(pkg_sim_control, 'config', 'motion_adapter.yaml'),
                    {'use_sim_time': use_sim_time},
                ],
            )
        )

    # 3. Sensor adapter nodes (PointCloud2 -> /scan + dynamic obstacle clustering)
    actions.extend([
        Node(
            package='go2edu_sensor_adapter',
            executable='lidar_processor_node',
            name='lidar_processor_node',
            output='screen',
            parameters=[
                os.path.join(pkg_sensor, 'config', 'lidar_processor.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
        Node(
            package='go2edu_sensor_adapter',
            executable='dynamic_obstacle_tracker_node',
            name='dynamic_obstacle_tracker_node',
            output='screen',
            parameters=[
                os.path.join(pkg_sensor, 'config', 'dynamic_obstacle_tracker.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        ),
    ])

    # 4. State adapter (single odom -> base_footprint -> base TF publisher + /odom)
    odom_noise_enabled = LaunchConfiguration('odom_noise_enabled').perform(context).strip().lower() == 'true'
    actions.append(
        Node(
            package='go2edu_state_adapter',
            executable='state_adapter_node',
            name='state_adapter_node',
            output='screen',
            parameters=[
                os.path.join(pkg_state, 'config', 'state_adapter.yaml'),
                {'use_sim_time': use_sim_time, 'odom_noise_enabled': odom_noise_enabled},
            ],
        )
    )

    # 5. Safety arbiter (/cmd_vel_monitored -> /cmd_vel_safe)
    actions.append(
        Node(
            package='go2edu_safety',
            executable='safety_arbiter_node',
            name='safety_arbiter_node',
            output='screen',
            parameters=[
                os.path.join(pkg_safety, 'config', 'safety_arbiter.yaml'),
                {'use_sim_time': use_sim_time},
            ],
        )
    )

    # 6. Sport bridge (/cmd_vel_safe -> /go2edu/cmd_vel_backend in simulation mode only)
    actions.append(
        Node(
            package='go2edu_sport_bridge',
            executable='sport_bridge_node',
            name='sport_bridge_node',
            output='screen',
            parameters=[
                os.path.join(pkg_sport, 'config', 'sport_bridge.yaml'),
                {'use_sim_time': use_sim_time, 'backend': backend},
            ],
        )
    )

    # 7. System health monitor (/go2edu/health/system)
    if launch_system_monitor:
        actions.append(
            Node(
                package='go2edu_bringup',
                executable='system_monitor.py',
                name='system_monitor',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    # 8. Optional RViz2
    if rviz_str == 'true':
        rviz_config = os.path.join(pkg_bringup, 'config', 'go2edu_nav.rviz')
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
    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch Gazebo GUI client (true/false)',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='world_01_empty_room',
            description='World name in go2edu_gazebo/worlds or path to .world file',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2 (true/false)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'sim_mode',
            default_value='quadruped',
            description='Simulation physics mode: quadruped or kinematic',
        ),
        DeclareLaunchArgument(
            'backend',
            default_value='simulation',
            description='Sport bridge backend (must be simulation)',
        ),
        DeclareLaunchArgument('x', default_value='0.0', description='Spawn X (m)'),
        DeclareLaunchArgument('y', default_value='0.0', description='Spawn Y (m)'),
        DeclareLaunchArgument('z', default_value='0.28', description='Spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw (rad)'),
        DeclareLaunchArgument(
            'dynamic_obstacles',
            default_value='auto',
            description='Start dynamic_obstacle_manager: auto, true, or false',
        ),
        DeclareLaunchArgument(
            'phase_offset_sec',
            default_value='0.0',
            description='Phase time offset (s) for dynamic obstacles',
        ),
        DeclareLaunchArgument(
            'enabled_obstacles',
            default_value='',
            description='Comma-separated dynamic obstacle names (empty=all)',
        ),
        DeclareLaunchArgument(
            'odom_noise_enabled',
            default_value='false',
            description='Enable Gaussian noise + drift in state_adapter_node',
        ),
        DeclareLaunchArgument(
            'launch_system_monitor',
            default_value='true',
            description='Start system_monitor node publishing /go2edu/health/system',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
