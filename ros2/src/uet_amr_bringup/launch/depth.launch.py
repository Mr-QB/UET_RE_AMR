"""
Start the Intel RealSense D435i through realsense2_camera.

Topics are under /camera/camera/: depth, color, aligned_depth_to_color and imu.
Its TF tree hangs from `camera_link`.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Describe what to launch."""
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('realsense2_camera'),
                    'launch',
                    'rs_launch.py',
                ])
            ),
            launch_arguments={
                'camera_name': 'camera',
                'camera_namespace': 'camera',
                'depth_module.depth_profile': '640x480x30',
                'rgb_camera.color_profile': '640x480x30',
                # The D435i's IMU as one stream instead of separate gyro and accel.
                'enable_gyro': 'true',
                'enable_accel': 'true',
                'unite_imu_method': '2',
                # Deliver depth and color as matched pairs.
                'enable_sync': 'true',
                # Depth re-projected into the color camera (aligned_depth_to_color).
                'align_depth.enable': 'true',
            }.items(),
        ),
    ])
