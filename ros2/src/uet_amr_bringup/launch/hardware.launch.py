"""Start the UET AMR base: robot description, controller manager and the two controllers.

  ros2 launch uet_amr_bringup hardware.launch.py                      # real ESP32 on /dev/esp32
  ros2 launch uet_amr_bringup hardware.launch.py serial_port:=/dev/ttyUSB0

Drive it with geometry_msgs/TwistStamped on /diff_drive_controller/cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')

    share = FindPackageShare('uet_amr_bringup')
    description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([share, 'urdf', 'uet_amr.urdf.xacro']),
            ' serial_port:=', serial_port]),
        value_type=str)
    controllers = PathJoinSubstitution([share, 'config', 'controllers.yaml'])
    geometry = PathJoinSubstitution([share, 'config', 'robot_geometry.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('serial_port', default_value='/dev/esp32'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),

        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers, geometry],
             remappings=[('~/robot_description', '/robot_description')], output='screen'),

        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60']),
        Node(package='controller_manager', executable='spawner',
             arguments=['diff_drive_controller', '--controller-manager-timeout', '60']),
    ])
