"""
Start the robot_localization EKF, which fuses wheel odometry and the D435i IMU.

It publishes /odometry/filtered and the odom -> base_link transform.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Describe what to launch."""
    ekf_params = PathJoinSubstitution([
        FindPackageShare('uet_amr_base'),
        'config',
        'ekf.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock instead of wall time',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[
                ekf_params,
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            output='screen',
        ),
    ])
