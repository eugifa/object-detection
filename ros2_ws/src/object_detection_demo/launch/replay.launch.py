from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def check_replay_exit(event, context):
    if event.returncode != 0 and not context.is_shutdown:
        raise RuntimeError(f'Station replay exited with status {event.returncode}')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='/data/stations'),
        DeclareLaunchArgument('output', default_value='/artifacts'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        ExecuteProcess(
            cmd=['ros2', 'run', 'object_detection_demo', 'replay',
                 '--bag', LaunchConfiguration('bag'),
                 '--output', LaunchConfiguration('output'),
                 '--rate', LaunchConfiguration('rate')],
            on_exit=check_replay_exit, output='screen'),
    ])
