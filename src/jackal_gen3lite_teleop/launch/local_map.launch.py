from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    resolution = LaunchConfiguration('resolution')
    map_rate = LaunchConfiguration('map_rate')
    publish_rate = LaunchConfiguration('publish_rate')
    pixel_stride = LaunchConfiguration('pixel_stride')

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='j100_0001'),
        DeclareLaunchArgument('resolution', default_value='0.07'),
        DeclareLaunchArgument('map_rate', default_value='5.0'),
        DeclareLaunchArgument('publish_rate', default_value='1.0'),
        DeclareLaunchArgument('pixel_stride', default_value='2'),
        Node(
            package='jackal_gen3lite_teleop',
            executable='local_map',
            name='local_map',
            parameters=[{
                'namespace': namespace,
                'resolution': ParameterValue(resolution, value_type=float),
                'map_rate': ParameterValue(map_rate, value_type=float),
                'publish_rate': ParameterValue(publish_rate, value_type=float),
                'pixel_stride': ParameterValue(pixel_stride, value_type=int),
            }],
            output='screen'),
    ])
