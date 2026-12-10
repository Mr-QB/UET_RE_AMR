"""
Bring up the whole robot: the base (ESP32, controllers, EKF), the RPLIDAR A3 and the D435i.

Start it with `ros2 launch uet_amr_bringup bringup.launch.py`. Add `serial_port:=/dev/ttyUSB0`
to use another ESP32 device, or `lidar_port:=/dev/ttyUSB1` to use another lidar device.
Add `sim:=true` to run against Isaac Sim, which replaces the ESP32 and the sensors.
Add `foxglove:=true` to stream the topics to Foxglove (see foxglove.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **kwargs):
    """Include another package's launch file."""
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
    """Describe what to launch."""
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
            'uet_amr_bringup',
            'foxglove.launch.py',
            launch_arguments={'sim': LaunchConfiguration('sim')}.items(),
            condition=IfCondition(LaunchConfiguration('foxglove')),
        ),
    ])
