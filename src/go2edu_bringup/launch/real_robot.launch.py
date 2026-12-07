import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    pkg_desc = get_package_share_directory('go2edu_description')
    pkg_sim_control = get_package_share_directory('go2edu_sim_control')
    pkg_sensor = get_package_share_directory('go2edu_sensor_adapter')
    pkg_safety = get_package_share_directory('go2edu_safety')
    pkg_sport = get_package_share_directory('go2edu_sport_bridge')
    pkg_mapping = get_package_share_directory('go2edu_mapping')
    pkg_nav = get_package_share_directory('go2edu_navigation')
    pkg_bringup = get_package_share_directory('go2edu_bringup')

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('bringup', 'mapping', 'navigation'):
        raise RuntimeError(f"Unsupported real_robot mode '{mode}'. Expected bringup, mapping, or navigation.")

    rviz_flag = LaunchConfiguration('rviz').perform(context).strip().lower() == 'true'
    planner = LaunchConfiguration('planner').perform(context).strip().lower()
    controller = LaunchConfiguration('controller').perform(context).strip().lower()
    localization_mode = LaunchConfiguration('localization_mode').perform(context).strip().lower()
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    posegraph = LaunchConfiguration('posegraph').perform(context).strip()
    real_bridge_script = LaunchConfiguration('real_bridge_script').perform(context).strip()
    lidar_params_file = LaunchConfiguration('lidar_params_file').perform(context).strip()
    vx_max = float(LaunchConfiguration('vx_max').perform(context))
    vy_max = float(LaunchConfiguration('vy_max').perform(context))
    wz_max = float(LaunchConfiguration('wz_max').perform(context))
    allow_hardware_tx = LaunchConfiguration('allow_hardware_tx').perform(context).strip().lower() == 'true'
    launch_system_monitor = LaunchConfiguration('launch_system_monitor').perform(context).strip().lower() == 'true'

    if not os.path.isfile(real_bridge_script):
        raise RuntimeError(f"Real SLAM bridge script not found: {real_bridge_script}")
    if not os.path.isfile(lidar_params_file):
        raise RuntimeError(f"Real LiDAR params file not found: {lidar_params_file}")

    xacro_file = os.path.join(pkg_desc, 'urdf', 'go2_edu.urdf.xacro')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file, ' sim_mode:=kinematic']),
        value_type=str,
    )

    actions = [
        # 1. Go2 EDU 12-DOF URDF TF tree (base -> radar -> lidar, imu, 12 leg joints)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        ),
        # 2. Calibrated v5 real L1 LiDAR + SportMode + LowState bridge
        ExecuteProcess(
            cmd=[
                'python3',
                real_bridge_script,
                '--ros-args',
                '--params-file',
                lidar_params_file,
                '-p',
                'robot_model:=go2_edu',
                '-p',
                'use_sim_time:=false',
            ],
            output='screen',
        ),
        # 3. Dynamic obstacle tracker on upright real L1 cloud (/utlidar/cloud_synced)
        Node(
            package='go2edu_sensor_adapter',
            executable='dynamic_obstacle_tracker_node',
            name='dynamic_obstacle_tracker_node',
            output='screen',
            parameters=[
                os.path.join(pkg_sensor, 'config', 'dynamic_obstacle_tracker.yaml'),
                {'use_sim_time': False, 'cloud_topic': '/utlidar/cloud_synced'},
            ],
        ),
        # 4. Safety arbiter (/cmd_vel_monitored or /cmd_vel_nav -> /cmd_vel_safe)
        Node(
            package='go2edu_safety',
            executable='safety_arbiter_node',
            name='safety_arbiter_node',
            output='screen',
            parameters=[
                os.path.join(pkg_safety, 'config', 'safety_arbiter.yaml'),
                {
                    'use_sim_time': False,
                    'vx_min': -0.20,
                    'vx_max': vx_max,
                    'vy_max': vy_max,
                    'wz_max': wz_max,
                },
            ],
        ),
        # 5. Continuous motion S-curve adapter (/cmd_vel_safe -> /cmd_vel)
        Node(
            package='go2edu_sim_control',
            executable='go2edu_motion_adapter_node',
            name='go2edu_motion_adapter',
            output='screen',
            parameters=[
                os.path.join(pkg_sim_control, 'config', 'motion_adapter.yaml'),
                {
                    'use_sim_time': False,
                    'input_topic': '/cmd_vel_safe',
                    'output_topic': '/cmd_vel',
                    'vx_min': -0.20,
                    'vx_max': vx_max,
                    'vy_max': vy_max,
                    'wz_max': wz_max,
                },
            ],
        ),
        # 6. Unlocked hardware sport bridge (/cmd_vel -> /api/sport/request)
        Node(
            package='go2edu_sport_bridge',
            executable='sport_bridge_node',
            name='sport_bridge_node',
            output='screen',
            parameters=[
                os.path.join(pkg_sport, 'config', 'sport_bridge_hardware.yaml'),
                {
                    'use_sim_time': False,
                    'backend': 'hardware',
                    'allow_hardware_tx': allow_hardware_tx,
                    'input_topic': '/cmd_vel',
                    'vx_min': -0.20,
                    'vx_max': vx_max,
                    'vy_max': vy_max,
                    'wz_max': wz_max,
                },
            ],
        ),
    ]

    if mode == 'mapping':
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_mapping, 'launch', 'mapping.launch.py')
                        ),
                        launch_arguments={'use_sim_time': 'false', 'rviz': 'false'}.items(),
                    )
                ],
            )
        )
    elif mode == 'navigation':
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_nav, 'launch', 'navigation.launch.py')
                        ),
                        launch_arguments={
                            'planner': planner,
                            'controller': controller,
                            'localization_mode': localization_mode,
                            'map': map_yaml,
                            'posegraph': posegraph,
                            'use_sim_time': 'false',
                            'launch_localization': 'true',
                        }.items(),
                    )
                ],
            )
        )

    if rviz_flag:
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
                parameters=[{'use_sim_time': False}],
            )
        )

    if launch_system_monitor:
        actions.append(
            Node(
                package='go2edu_bringup',
                executable='system_monitor.py',
                name='system_monitor',
                output='screen',
                parameters=[{'use_sim_time': False}],
            )
        )

    return actions


def generate_launch_description():
    repo_root = '/mnt/e/AI-AGENT/ANTIGRAVITY-PROJECT/unitree-go2w-wsl2'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='navigation', description='bringup, mapping, or navigation'),
        DeclareLaunchArgument('rviz', default_value='true', description='Launch RViz2'),
        DeclareLaunchArgument('planner', default_value='smac2d', description='navfn or smac2d'),
        DeclareLaunchArgument('controller', default_value='mppi_omni', description='mppi_omni, mppi_diff, or rpp'),
        DeclareLaunchArgument('localization_mode', default_value='amcl', description='amcl or slam_toolbox'),
        DeclareLaunchArgument('map', default_value='', description='Saved map .yaml path'),
        DeclareLaunchArgument('posegraph', default_value='', description='Optional .posegraph path'),
        DeclareLaunchArgument(
            'real_bridge_script',
            default_value=os.path.join(repo_root, 'scripts', 'go2w_real_slam_bridge.py'),
            description='Path to calibrated Go2 EDU v5 L1/odom bridge script',
        ),
        DeclareLaunchArgument(
            'lidar_params_file',
            default_value=os.path.join(repo_root, 'scripts', 'go2w_real_slam_params.yaml'),
            description='Path to calibrated L1 mount RPY YAML',
        ),
        DeclareLaunchArgument('vx_max', default_value='0.30', description='Max forward speed (m/s)'),
        DeclareLaunchArgument('vy_max', default_value='0.15', description='Max lateral speed (m/s)'),
        DeclareLaunchArgument('wz_max', default_value='0.50', description='Max yaw rate (rad/s)'),
        DeclareLaunchArgument('allow_hardware_tx', default_value='true', description='Allow /api/sport/request TX'),
        DeclareLaunchArgument('launch_system_monitor', default_value='true', description='Launch system_monitor'),
        OpaqueFunction(function=_launch_setup),
    ])
