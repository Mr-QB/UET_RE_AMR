"""Base: description, controllers and EKF. In sim, Isaac Sim replaces the ESP32 and controllers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controllers = PathJoinSubstitution([
        FindPackageShare('uet_amr_base'),
        'config',
        'controllers.yaml',
    ])
    # Generated from common/config.yaml when uet_amr_description is built.
    geometry = PathJoinSubstitution([
        FindPackageShare('uet_amr_description'),
        'config',
        'robot_geometry.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/amr_base',
            description='ESP32 serial device',
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Run against Isaac Sim instead of the ESP32',
        ),
        # Publishes /robot_description, which the controller manager reads.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('uet_amr_description'),
                    'launch',
                    'description.launch.py',
                ])
            ),
            launch_arguments={
                'serial_port': LaunchConfiguration('serial_port'),
                'sim': LaunchConfiguration('sim'),
            }.items(),
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers, geometry],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('sim')),
        ),
        # The spawners wait up to 60 s for the controller manager above.
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60'],
            condition=UnlessCondition(LaunchConfiguration('sim')),
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['diff_drive_controller', '--controller-manager-timeout', '60'],
            condition=UnlessCondition(LaunchConfiguration('sim')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('uet_amr_base'),
                    'launch',
                    'ekf.launch.py',
                ])
            ),
            launch_arguments={'use_sim_time': LaunchConfiguration('sim')}.items(),
        ),
    ])
