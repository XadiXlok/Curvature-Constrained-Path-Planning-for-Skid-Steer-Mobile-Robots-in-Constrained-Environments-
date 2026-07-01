import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('path_planner_follower')
    config_file = os.path.join(package_share, 'config', 'controllers.yaml')

    return LaunchDescription([
        Node(
            package='path_planner_follower',
            executable='waypoint_sorter',
            name='waypoint_sorter',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='path_planner_follower',
            executable='follow_the_carrot',
            name='follow_the_carrot_controller',
            output='screen',
            parameters=[config_file],
        ),
    ])
