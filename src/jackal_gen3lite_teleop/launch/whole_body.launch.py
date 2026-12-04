from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    odom_topic = LaunchConfiguration('odom_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='j100_0001'),
        DeclareLaunchArgument('odom_topic', default_value='ground_truth/odom'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        Node(
            package='jackal_gen3lite_teleop',
            executable='whole_body',
            name='whole_body',
            parameters=[{
                'namespace': namespace,
                'odom_topic': odom_topic,
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            }],
            output='screen'),
    ])
