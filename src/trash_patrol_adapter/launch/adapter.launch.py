import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('trash_patrol_adapter'),
        'config', 'adapter.yaml')
    return LaunchDescription([
        Node(
            package='trash_patrol_adapter',
            executable='adapter_node',
            name='nav_adapter',
            output='screen',
            parameters=[default_config],
        ),
    ])
