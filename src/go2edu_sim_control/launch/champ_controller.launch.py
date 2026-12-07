import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_sim_control = get_package_share_directory('go2edu_sim_control')

    joints_config = os.path.join(pkg_sim_control, 'config', 'joints', 'joints.yaml')
    gait_config = os.path.join(pkg_sim_control, 'config', 'gait', 'gait.yaml')
    links_config = os.path.join(pkg_sim_control, 'config', 'links', 'links.yaml')
    motion_adapter_config = os.path.join(pkg_sim_control, 'config', 'motion_adapter.yaml')

    model_path = PathJoinSubstitution([
        FindPackageShare('go2edu_description'),
        'urdf',
        'go2_edu.urdf.xacro',
    ])

    bringup_launch_path = PathJoinSubstitution([
        FindPackageShare('champ_bringup'),
        'launch',
        'bringup.launch.py',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name',
            default_value='go2_edu',
            description='Robot name passed to CHAMP bringup',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'gazebo',
            default_value='true',
            description='Running inside Gazebo Classic simulation',
        ),
        DeclareLaunchArgument(
            'publish_odom_tf',
            default_value='false',
            description='Disable CHAMP odom TF (state_adapter publishes odom->base_footprint->base)',
        ),
        DeclareLaunchArgument(
            'gazebo_ground_truth',
            default_value='true',
            description='Use Gazebo ground truth instead of CHAMP EKF/state_estimation',
        ),
        DeclareLaunchArgument(
            'joint_controller_topic',
            default_value='/joint_group_effort_controller/joint_trajectory',
            description='Trajectory topic for ros2_control joint_group_effort_controller',
        ),
        DeclareLaunchArgument(
            'launch_motion_adapter',
            default_value='true',
            description='Launch 50Hz go2edu_motion_adapter node alongside CHAMP',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch_path),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'description_path': model_path,
                'base_link_frame': 'base',
                'robot_name': LaunchConfiguration('robot_name'),
                'gazebo': LaunchConfiguration('gazebo'),
                'rviz': 'false',
                'joint_hardware_connected': 'false',
                'publish_joint_control': 'true',
                'publish_foot_contacts': 'true',
                'close_loop_odom': 'true',
                'publish_odom_tf': LaunchConfiguration('publish_odom_tf'),
                'gazebo_ground_truth': LaunchConfiguration('gazebo_ground_truth'),
                'joint_controller_topic': LaunchConfiguration('joint_controller_topic'),
                'joints_map_path': joints_config,
                'links_map_path': links_config,
                'gait_config_path': gait_config,
            }.items(),
        ),
        Node(
            package='go2edu_sim_control',
            executable='go2edu_motion_adapter_node',
            name='go2edu_motion_adapter',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_motion_adapter')),
            parameters=[
                motion_adapter_config,
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
