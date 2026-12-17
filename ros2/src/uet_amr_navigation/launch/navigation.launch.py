"""Nav2 on a saved map: AMCL, Smac 2D planner, pure pursuit and a collision monitor.

Start bringup first.

Velocity path, all TwistStamped:
    controller / behaviors -> nav/cmd_vel_raw -> velocity_smoother -> nav/cmd_vel_smoothed
    -> collision_monitor -> cmd_vel_nav -> twist_mux (teleop.launch.py),
    where the gamepad overrides it
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def nav2_node(package, executable, remappings=()):
    # No name=: it would also rename the costmap nodes that live in the same process.
    return Node(
        package=package,
        executable=executable,
        parameters=[LaunchConfiguration('params_file')],
        remappings=list(remappings),
        output='screen',
    )


def lifecycle_manager(name, node_names):
    return Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name=name,
        parameters=[{'autostart': True, 'node_names': node_names}],
        output='screen',
    )


def generate_launch_description():
    share = FindPackageShare('uet_amr_navigation')

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Map yaml file, as saved by save_map.launch.py'),
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Use /clock as the time (Isaac Sim)',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([share, 'config', 'nav2.yaml']),
            description='Nav2 parameter file',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Open RViz to set the initial pose and send goals',
        ),
        SetParameter('use_sim_time', LaunchConfiguration('sim')),

        # Localization
        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[
                LaunchConfiguration('params_file'),
                {'yaml_filename': LaunchConfiguration('map')},
            ],
            output='screen',
        ),
        nav2_node('nav2_amcl', 'amcl'),
        lifecycle_manager('lifecycle_manager_localization', ['map_server', 'amcl']),

        # Navigation
        nav2_node('nav2_controller', 'controller_server', [('cmd_vel', 'nav/cmd_vel_raw')]),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', [('cmd_vel', 'nav/cmd_vel_raw')]),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', [
            ('cmd_vel', 'nav/cmd_vel_raw'),
            ('cmd_vel_smoothed', 'nav/cmd_vel_smoothed'),
        ]),
        nav2_node('nav2_collision_monitor', 'collision_monitor'),
        lifecycle_manager('lifecycle_manager_navigation', [
            'controller_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'velocity_smoother',
            'collision_monitor',
        ]),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'navigation.rviz'])],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
