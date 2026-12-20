from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    output_dir = LaunchConfiguration('output_dir')
    yaw_count = LaunchConfiguration('yaw_count')
    camera_x = LaunchConfiguration('camera_x')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='j100_0001'),
        DeclareLaunchArgument(
            'output_dir',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'),
                'jackal_gen3lite_sim_v3',
                'data',
                'scan',
            ])),
        DeclareLaunchArgument('yaw_count', default_value='16'),
        DeclareLaunchArgument('camera_x', default_value='0.35'),
        Node(
            package='jackal_gen3lite_teleop',
            executable='scene_scan',
            name='scene_scan',
            parameters=[{
                'namespace': namespace,
                'output_dir': output_dir,
                'yaw_count': ParameterValue(yaw_count, value_type=int),
                'camera_x': ParameterValue(camera_x, value_type=float),
            }],
            output='screen'),
    ])
