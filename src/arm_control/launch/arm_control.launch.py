from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='arm_control',
            executable='trajectory_server',
            name='trajectory_server',
        ),
        Node(
            package='arm_control',
            executable='shape_drawer',
            name='shape_drawer',
            prefix='x-terminal-emulator -e',
        ),
    ])
