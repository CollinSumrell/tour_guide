import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # get the localization and nav2 launchers, map, and nav2 params
    tour_share = get_package_share_directory('tour_guide')
    navigation_share = get_package_share_directory('turtlebot4_navigation')
    localization_launch = os.path.join(
        navigation_share, 'launch', 'localization.launch.py'
    )
    nav2_launch = os.path.join(navigation_share, 'launch', 'nav2.launch.py')
    map_file = os.path.join(
        os.path.expanduser('~'), 'tour_data', 'map.yaml'
    )
    params_file = os.path.join(tour_share, 'config', 'nav2_roomba.yaml')

    # autostart is off for both since nav_startup brings them up in order
    # due to issues with them, which is explained more in our report
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                'map': map_file,
                'use_sim_time': 'false',
                'autostart': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'use_sim_time': 'false',
                'autostart': 'false',
                'params_file': params_file,
            }.items(),
        ),
        Node(
            package='tour_guide',
            executable='nav_startup',
            output='screen',
        ),
    ])
