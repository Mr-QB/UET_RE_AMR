"""View-only Foxglove bridge on ws://<robot-ip>:<foxglove_port> (default 8765)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Describe what to launch."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Use /clock as the time (Isaac Sim)',
        ),
        DeclareLaunchArgument(
            'foxglove_port',
            default_value='8765',
            description='Foxglove bridge port',
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            parameters=[{
                'port': LaunchConfiguration('foxglove_port'),
                'address': '0.0.0.0',
                # View-only; `assets` serves the URDF meshes.
                'capabilities': ['connectionGraph', 'assets'],
                'use_sim_time': LaunchConfiguration('sim'),
            }],
            output='screen',
        ),
    ])
