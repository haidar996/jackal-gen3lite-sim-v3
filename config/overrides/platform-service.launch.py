from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    setup_path = LaunchConfiguration('setup_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')

    args = [
        DeclareLaunchArgument(
            'setup_path',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'), 'jackal_gen3lite_sim_v3/config/'])),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('namespace', default_value='j100_0001'),
    ]

    pkg_clearpath_common = FindPackageShare('clearpath_common')
    launch_file_platform = PathJoinSubstitution([
        pkg_clearpath_common, 'launch', 'platform.launch.py'])

    launch_platform = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([launch_file_platform]),
        launch_arguments=[
            ('setup_path', setup_path),
            ('use_sim_time', use_sim_time),
            ('namespace', namespace),
            ('enable_ekf', 'false'),
            ('use_manipulation_controllers', 'true'),
        ])

    node_cmd_vel_bridge = Node(
        name='cmd_vel_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        namespace=namespace,
        output='screen',
        arguments=[
            [namespace, '/cmd_vel@geometry_msgs/msg/TwistStamped[gz.msgs.Twist'],
            ['/model/', namespace, '/robot/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist'],
        ],
        remappings=[
            ([namespace, '/cmd_vel'], 'cmd_vel'),
            (['/model/', namespace, '/robot/cmd_vel'], 'platform/cmd_vel'),
        ],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    node_model_tf_bridge = Node(
        name='model_tf_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        namespace=namespace,
        output='screen',
        arguments=[
            ['/model/', namespace, '/robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        ],
        remappings=[
            (['/model/', namespace, '/robot/tf'], 'tf'),
        ],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    ld = LaunchDescription()
    for arg in args:
        ld.add_action(arg)
    ld.add_action(launch_platform)
    ld.add_action(node_cmd_vel_bridge)
    ld.add_action(node_model_tf_bridge)
    return ld
