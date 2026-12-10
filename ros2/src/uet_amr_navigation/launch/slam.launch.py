"""
Build a map with slam_toolbox from the RPLIDAR A3 scan (/scan) and the EKF odometry.

Start the robot first (`ros2 launch uet_amr_bringup bringup.launch.py`), then this.
slam_toolbox publishes the map -> odom transform and the /map topic.
Save the map with `save_map.launch.py map_filename:=<name>`.
Use `sim:=true` when running against Isaac Sim (uses /clock as the time).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Describe what to launch."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Use /clock as the time (Isaac Sim)',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('uet_amr_navigation'), 'config', 'slam.yaml']),
            description='slam_toolbox parameter file',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('sim'),
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        ),
    ])
