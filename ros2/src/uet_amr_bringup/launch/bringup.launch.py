"""Whole robot: base, lidar and depth camera. Gamepad teleop on by default, optional Foxglove."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **kwargs):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare(package),
                'launch',
                launch_file,
            ])
        ),
        **kwargs
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/amr_base',
            description='ESP32 serial device',
        ),
        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/rplidar',
            description='RPLIDAR serial device',
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Run against Isaac Sim instead of the real hardware',
        ),
        DeclareLaunchArgument(
            'foxglove',
            default_value='false',
            description='Stream the topics to Foxglove',
        ),
        DeclareLaunchArgument(
            'teleop',
            default_value='true',
            description='Drive with the gamepad (hold L2); the pad overrides navigation',
        ),
        include(
            'uet_amr_base',
            'base.launch.py',
            launch_arguments={
                'serial_port': LaunchConfiguration('serial_port'),
                'sim': LaunchConfiguration('sim'),
            }.items(),
        ),
        include(
            'uet_amr_bringup',
            'lidar.launch.py',
            launch_arguments={
                'lidar_port': LaunchConfiguration('lidar_port'),
            }.items(),
            condition=UnlessCondition(LaunchConfiguration('sim')),
        ),
        include(
            'uet_amr_bringup',
            'depth.launch.py',
            condition=UnlessCondition(LaunchConfiguration('sim')),
        ),
        include(
            'uet_amr_teleop',
            'teleop.launch.py',
            launch_arguments={
                'gamepad': LaunchConfiguration('teleop'),
                'sim': LaunchConfiguration('sim'),
            }.items(),
        ),
        include(
            'uet_amr_bringup',
            'foxglove.launch.py',
            launch_arguments={'sim': LaunchConfiguration('sim')}.items(),
            condition=IfCondition(LaunchConfiguration('foxglove')),
        ),
    ])
