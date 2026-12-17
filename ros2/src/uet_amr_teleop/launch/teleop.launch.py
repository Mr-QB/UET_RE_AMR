"""Gamepad teleop: hold L2 and push the left stick. The pad overrides navigation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_dir = PathJoinSubstitution([FindPackageShare('uet_amr_teleop'), 'config'])
    teleop_config = PathJoinSubstitution([config_dir, 'teleop.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/diff_drive_controller/cmd_vel',
            description='Where the muxed velocity commands go',
        ),
        Node(
            package='joy',
            executable='joy_node',
            parameters=[teleop_config],
            output='screen',
        ),
        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[teleop_config],
            remappings=[('cmd_vel', 'cmd_vel_joy')],
            output='screen',
        ),
        Node(
            package='twist_mux',
            executable='twist_mux',
            parameters=[PathJoinSubstitution([config_dir, 'twist_mux.yaml'])],
            remappings=[('cmd_vel_out', LaunchConfiguration('cmd_vel_topic'))],
            output='screen',
        ),
    ])
