import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('trash_patrol_nav')

    return LaunchDescription([
        Node(
            package='trash_patrol_nav',
            executable='nav_manager',
            name='nav_manager',
            namespace='trash_patrol',
            parameters=[{
                'use_sim_time': True,
                'places_file': os.path.join(
                    package_share, 'config', 'places.yaml'),
            }],
            output='screen',
        ),
    ])
