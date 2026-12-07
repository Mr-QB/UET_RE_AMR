"""
Publish the robot description with robot_state_publisher, built from uet_amr.urdf.xacro.

Use `serial_port:=/dev/ttyUSB0` to change the ESP32 device in the ros2_control block.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Describe what to launch."""
    xacro_file = PathJoinSubstitution([
        FindPackageShare('uet_amr_description'),
        'urdf',
        'uet_amr.urdf.xacro',
    ])
    # xacro <file> serial_port:=<value>; the argument is declared below and resolved at launch.
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'),
            ' ',
            xacro_file,
            ' serial_port:=',
            LaunchConfiguration('serial_port'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/amr_base',
            description='ESP32 serial device (goes into the ros2_control block)',
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Use /clock as the time (Isaac Sim)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': LaunchConfiguration('sim'),
            }],
            output='screen',
        ),
    ])
