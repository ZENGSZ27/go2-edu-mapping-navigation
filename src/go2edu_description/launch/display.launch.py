from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_desc = FindPackageShare('go2edu_description')
    xacro_path = PathJoinSubstitution([pkg_desc, 'urdf', 'go2_edu.urdf.xacro'])
    rviz_config = PathJoinSubstitution([pkg_desc, 'config', 'rviz_config.rviz'])

    declare_sim_mode = DeclareLaunchArgument(
        'sim_mode',
        default_value='quadruped',
        description='Simulation mode: quadruped or kinematic',
    )

    robot_description = Command([
        FindExecutable(name='xacro'), ' ',
        xacro_path, ' ',
        'sim_mode:=', LaunchConfiguration('sim_mode'),
    ])

    return LaunchDescription([
        declare_sim_mode,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            additional_env={
                'MESA_D3D12_DEFAULT_ADAPTER_NAME': 'NVIDIA',
                'GALLIUM_DRIVER': 'd3d12',
                'QT_X11_NO_MITSHM': '1',
            },
            output='screen',
        ),
    ])
