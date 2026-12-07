from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='trash_patrol_arm_mock',
            executable='arm_mock',
            name='arm_mock',
            namespace='trash_patrol',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
