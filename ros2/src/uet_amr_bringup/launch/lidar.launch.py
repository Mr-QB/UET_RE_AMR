"""
Start the Slamtec RPLIDAR A3, which publishes LaserScan on /scan in the `front_lidar` frame.

Use `lidar_port:=/dev/ttyUSB1` to change the serial device (default /dev/rplidar).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Describe what to launch."""
    return LaunchDescription([
        # Named lidar_port, not serial_port: an included launch file shares its parent's
        # arguments, and bringup.launch.py already has a serial_port for the ESP32.
        # The default is the stable name from hardware/udev/99-rplidar.rules.
        DeclareLaunchArgument(
            'lidar_port',
            default_value='/dev/rplidar',
            description='RPLIDAR serial device (the serial_port parameter of rplidar_ros)',
        ),
        Node(
            package='rplidar_ros',
            executable='rplidar_composition',
            name='rplidar_node',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': 256000,  # A3
                'frame_id': 'front_lidar',
                'inverted': False,
                'angle_compensate': True,
                'scan_mode': '',  # '' = the A3's default mode
            }],
            output='screen',
            # The node exits when the lidar is not powered or enumerated yet; try again.
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
