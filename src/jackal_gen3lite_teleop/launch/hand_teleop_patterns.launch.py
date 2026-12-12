from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    python = LaunchConfiguration('python')
    args = [
        DeclareLaunchArgument(
            'python',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'),
                'jackal_gen3lite_sim_v3',
                '.venv-hand',
                'bin',
                'python',
            ]),
        ),
    ]
    hand_teleop = ExecuteProcess(
        cmd=[python, '-m', 'jackal_gen3lite_teleop.hand_teleop_patterns'],
        output='screen',
    )
    return LaunchDescription(args + [hand_teleop])
