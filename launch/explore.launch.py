"""Launch file for the 3D autonomous exploration system."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('drone_explore')
    config_file = os.path.join(pkg_dir, 'config', 'explore_params.yaml')

    test_mode_arg = DeclareLaunchArgument(
        'test_mode', default_value='true',
        description='Run in test mode (no MAVROS required)')

    return LaunchDescription([
        test_mode_arg,

        Node(
            package='drone_explore',
            executable='mapper_3d',
            name='mapper_3d',
            output='screen',
            parameters=[config_file]),
        Node(
            package='drone_explore',
            executable='perception',
            name='perception',
            output='screen',
            parameters=[config_file]),
        Node(
            package='drone_explore',
            executable='explorer',
            name='explorer',
            output='screen',
            parameters=[config_file]),
        Node(
            package='drone_explore',
            executable='planner_3d',
            name='planner_3d',
            output='screen',
            parameters=[config_file]),
        Node(
            package='drone_explore',
            executable='flight_controller',
            name='flight_controller',
            output='screen',
            parameters=[config_file,
                        {'test_mode': LaunchConfiguration('test_mode')}]),
        Node(
            package='drone_explore',
            executable='visualizer',
            name='visualizer',
            output='screen',
            parameters=[config_file]),
    ])
