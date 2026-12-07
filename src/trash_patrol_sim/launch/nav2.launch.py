import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory('trash_patrol_sim')
    nav2_share = get_package_share_directory('nav2_bringup')

    gui = LaunchConfiguration('gui')
    map_yaml = os.path.join(
        package_share, 'maps', 'indoor_map.yaml')
    params_file = os.path.join(
        package_share, 'config', 'nav', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start gzclient'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(package_share, 'launch', 'sim.launch.py')),
            launch_arguments={'gui': gui}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'slam': 'False',
                'map': map_yaml,
                'use_sim_time': 'True',
                'params_file': params_file,
                'autostart': 'True',
                'use_composition': 'False',
            }.items(),
        ),
    ])
