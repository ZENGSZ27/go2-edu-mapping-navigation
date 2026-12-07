import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _strip_posegraph_ext(path: str) -> str:
    if path.endswith('.posegraph'):
        return path[:-len('.posegraph')]
    if path.endswith('.data'):
        return path[:-len('.data')]
    return path


def _launch_setup(context, *args, **kwargs):
    pkg_mapping = get_package_share_directory('go2edu_mapping')

    localization_mode = LaunchConfiguration('localization_mode').perform(context).strip().lower()
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    use_sim_time = use_sim_time_str == 'true'
    autostart_str = LaunchConfiguration('autostart').perform(context).strip().lower()
    autostart = autostart_str == 'true'
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    posegraph = LaunchConfiguration('posegraph').perform(context).strip()
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    slam_params_file = LaunchConfiguration('slam_params_file').perform(context).strip()
    launch_map_server = LaunchConfiguration('launch_map_server').perform(context).strip().lower() == 'true'

    if localization_mode not in ('amcl', 'slam_toolbox'):
        raise RuntimeError(
            f"Unsupported localization_mode '{localization_mode}'. Expected 'amcl' or 'slam_toolbox'."
        )

    if not params_file:
        params_file = os.path.join(pkg_mapping, 'config', 'amcl_localization.yaml')
    if not slam_params_file:
        slam_params_file = os.path.join(pkg_mapping, 'config', 'slam_toolbox_localization.yaml')

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    actions = []

    if localization_mode == 'amcl':
        if not map_yaml or not os.path.isfile(map_yaml):
            raise RuntimeError(
                f"AMCL localization requires an existing 'map' YAML file, got: '{map_yaml}'"
            )

        configured_params = ParameterFile(
            RewrittenYaml(
                source_file=params_file,
                root_key='',
                param_rewrites={
                    'use_sim_time': use_sim_time_str,
                    'yaml_filename': map_yaml,
                },
                convert_types=True,
            ),
            allow_substs=True,
        )

        actions.extend([
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[
                    {'use_sim_time': use_sim_time},
                    {'autostart': autostart},
                    {'node_names': ['map_server', 'amcl']},
                ],
            ),
        ])
    else:
        # localization_mode == 'slam_toolbox':
        # slam_toolbox is the ONLY map->odom broadcaster; map_server (if map provided) only serves /map.
        posegraph_stem = ''
        if posegraph:
            posegraph_stem = _strip_posegraph_ext(posegraph)
        elif map_yaml and map_yaml.endswith('.yaml'):
            candidate = map_yaml[:-len('.yaml')]
            if os.path.isfile(candidate + '.posegraph'):
                posegraph_stem = candidate

        slam_overrides = {'use_sim_time': use_sim_time}
        if posegraph_stem:
            if not os.path.isfile(posegraph_stem + '.posegraph'):
                raise RuntimeError(
                    f"SLAM Toolbox posegraph file not found: '{posegraph_stem}.posegraph'"
                )
            slam_overrides['map_file_name'] = posegraph_stem

        actions.append(
            Node(
                package='slam_toolbox',
                executable='localization_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    slam_params_file,
                    slam_overrides,
                ],
            )
        )

        if launch_map_server and map_yaml:
            if not os.path.isfile(map_yaml):
                raise RuntimeError(f"Map YAML file not found for map_server: '{map_yaml}'")
            configured_map_params = ParameterFile(
                RewrittenYaml(
                    source_file=params_file,
                    root_key='',
                    param_rewrites={
                        'use_sim_time': use_sim_time_str,
                        'yaml_filename': map_yaml,
                    },
                    convert_types=True,
                ),
                allow_substs=True,
            )
            actions.extend([
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    output='screen',
                    parameters=[configured_map_params],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_localization',
                    output='screen',
                    parameters=[
                        {'use_sim_time': use_sim_time},
                        {'autostart': autostart},
                        {'node_names': ['map_server']},
                    ],
                ),
            ])

    return actions


def generate_launch_description():
    pkg_mapping = get_package_share_directory('go2edu_mapping')

    return LaunchDescription([
        DeclareLaunchArgument(
            'localization_mode',
            default_value='amcl',
            description='Localization backend (single map->odom publisher): amcl or slam_toolbox',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to saved map .yaml file',
        ),
        DeclareLaunchArgument(
            'posegraph',
            default_value='',
            description='Optional .posegraph path (or stem) for slam_toolbox localization',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically activate lifecycle nodes',
        ),
        DeclareLaunchArgument(
            'launch_map_server',
            default_value='true',
            description='Launch map_server alongside slam_toolbox localization when map is set',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_mapping, 'config', 'amcl_localization.yaml'),
            description='Path to AMCL and map_server parameter YAML',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_mapping, 'config', 'slam_toolbox_localization.yaml'),
            description='Path to slam_toolbox localization parameter YAML',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
