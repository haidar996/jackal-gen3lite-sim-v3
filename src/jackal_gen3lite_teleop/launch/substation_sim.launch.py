import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    clearpath_gz = get_package_share_directory('clearpath_gz')
    teleop = get_package_share_directory('jackal_gen3lite_teleop')
    world_file = os.path.join(teleop, 'worlds', 'substation')
    rviz_config = os.path.join(teleop, 'rviz', 'substation.rviz')

    setup_path = LaunchConfiguration('setup_path')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    use_ground_truth = LaunchConfiguration('use_ground_truth')
    publish_links = LaunchConfiguration('publish_links')
    use_target_marker = LaunchConfiguration('use_target_marker')
    use_depth_view = LaunchConfiguration('use_depth_view')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    arguments = [
        DeclareLaunchArgument(
            'setup_path',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'), 'jackal_gen3lite_sim_v3/config/'])),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('namespace', default_value='j100_0001'),
        DeclareLaunchArgument('use_ground_truth', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('publish_links', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_target_marker', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_depth_view', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.3'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(clearpath_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments=[
            ('world', world_file),
            ('headless', headless),
            ('setup_path', setup_path),
        ])

    robot_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(clearpath_gz, 'launch', 'robot_spawn.launch.py')),
        launch_arguments=[
            ('generate', 'false'),
            ('use_sim_time', use_sim_time),
            ('setup_path', setup_path),
            ('world', 'substation'),
            ('x', x),
            ('y', y),
            ('z', z),
            ('yaw', yaw),
        ])

    ground_truth = Node(
        package='jackal_gen3lite_teleop',
        executable='ground_truth_odom',
        name='ground_truth_odom',
        namespace=namespace,
        parameters=[{
            'world': 'substation',
            'robot_namespace': namespace,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'rate': 20.0,
            'publish_links': ParameterValue(publish_links, value_type=bool),
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        condition=IfCondition(use_ground_truth),
        output='screen')

    markers = Node(
        package='jackal_gen3lite_teleop',
        executable='substation_markers',
        name='substation_markers',
        parameters=[{'frame': 'odom'}],
        output='screen')

    target_marker = Node(
        package='jackal_gen3lite_teleop',
        executable='target_marker',
        name='target_marker',
        parameters=[{
            'frame': 'odom',
            'start': [1.0, 0.0, 0.6],
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        condition=IfCondition(use_target_marker),
        output='screen')

    depth_view = Node(
        package='jackal_gen3lite_teleop',
        executable='depth_view',
        name='depth_view',
        parameters=[{
            'namespace': namespace,
            'near': 0.3,
            'far': 8.0,
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        condition=IfCondition(use_depth_view),
        output='screen')

    rviz_view = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=namespace,
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        condition=IfCondition(rviz),
        output='screen')

    return LaunchDescription(
        arguments + [gz_sim, robot_spawn, ground_truth, markers,
                     target_marker, depth_view, rviz_view])
