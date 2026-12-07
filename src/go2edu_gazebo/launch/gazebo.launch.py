import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node


def _resolve_world_path(world_arg: str, pkg_gazebo_share: str) -> str:
    if os.path.isfile(world_arg):
        return world_arg
    candidate = os.path.join(pkg_gazebo_share, 'worlds', world_arg)
    if os.path.isfile(candidate):
        return candidate
    if not world_arg.endswith('.world'):
        candidate_ext = os.path.join(pkg_gazebo_share, 'worlds', f'{world_arg}.world')
        if os.path.isfile(candidate_ext):
            return candidate_ext
    raise RuntimeError(f'Gazebo world file not found: {world_arg}')


def _launch_setup(context, *args, **kwargs):
    pkg_gazebo_share = get_package_share_directory('go2edu_gazebo')
    pkg_desc_share = get_package_share_directory('go2edu_description')
    pkg_gazebo_ros_share = get_package_share_directory('gazebo_ros')

    world_arg = LaunchConfiguration('world').perform(context)
    gui_flag = LaunchConfiguration('gui').perform(context).lower() == 'true'
    rviz_flag = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    use_sim_time_flag = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    sim_mode = LaunchConfiguration('sim_mode').perform(context).strip()
    dyn_obs_arg = LaunchConfiguration('dynamic_obstacles').perform(context).strip().lower()

    if sim_mode not in ('quadruped', 'kinematic'):
        raise RuntimeError(f"Unsupported sim_mode '{sim_mode}'. Expected 'quadruped' or 'kinematic'.")

    world_path = _resolve_world_path(world_arg, pkg_gazebo_share)
    xacro_file = os.path.join(pkg_desc_share, 'urdf', 'go2_edu.urdf.xacro')
    controller_yaml = os.path.join(pkg_desc_share, 'config', 'joint_controller.yaml')
    rviz_config = os.path.join(pkg_desc_share, 'config', 'rviz_config.rviz')

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' ',
        f'sim_mode:={sim_mode}',
    ])

    actions = []

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros_share, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={
                'server_required': 'true',
                'world': world_path,
            }.items(),
        )
    )

    if gui_flag:
        actions.append(
            GroupAction(
                actions=[
                    SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
                    SetEnvironmentVariable('LP_NUM_THREADS', '4'),
                    SetEnvironmentVariable('QT_X11_NO_MITSHM', '1'),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(pkg_gazebo_ros_share, 'launch', 'gzclient.launch.py')
                        )
                    ),
                ]
            )
        )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time_flag,
        }],
    )
    actions.append(robot_state_publisher_node)

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'go2_edu',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x').perform(context),
            '-y', LaunchConfiguration('y').perform(context),
            '-z', LaunchConfiguration('z').perform(context),
            '-Y', LaunchConfiguration('yaw').perform(context),
            '-timeout', '120',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time_flag}],
    )
    actions.append(spawn_entity_node)

    if sim_mode == 'quadruped':
        joint_state_broadcaster_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--param-file', controller_yaml,
            ],
            output='screen',
            parameters=[{'use_sim_time': use_sim_time_flag}],
        )

        joint_group_effort_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_group_effort_controller',
                '--controller-manager', '/controller_manager',
                '--param-file', controller_yaml,
            ],
            output='screen',
            parameters=[{'use_sim_time': use_sim_time_flag}],
        )

        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_entity_node,
                    on_exit=[joint_state_broadcaster_spawner],
                )
            )
        )
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[joint_group_effort_controller_spawner],
                )
            )
        )

    enable_dyn = (dyn_obs_arg == 'true') or (
        dyn_obs_arg == 'auto' and 'world_05' in os.path.basename(world_path)
    )
    if enable_dyn:
        phase_offset_sec = float(LaunchConfiguration('phase_offset_sec').perform(context))
        enabled_obstacles = LaunchConfiguration('enabled_obstacles').perform(context).strip()
        actions.append(
            Node(
                package='go2edu_gazebo',
                executable='dynamic_obstacle_manager.py',
                name='dynamic_obstacle_manager',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time_flag,
                    'phase_offset_sec': phase_offset_sec,
                    'enabled_obstacles': enabled_obstacles,
                }],
            )
        )

    if rviz_flag:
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
                parameters=[{'use_sim_time': use_sim_time_flag}],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='world_01_empty_room.world',
            description='World file name in go2edu_gazebo/worlds or absolute path',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch Gazebo GUI client',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2',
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
        OpaqueFunction(function=_launch_setup),
    ])
