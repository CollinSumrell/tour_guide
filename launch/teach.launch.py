import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # get the follow and slam launchers
    tour_share = get_package_share_directory('tour_guide')
    navigation_share = get_package_share_directory('turtlebot4_navigation')
    follow_launch = os.path.join(tour_share, 'launch', 'follow.launch.py')
    slam_launch = os.path.join(navigation_share, 'launch', 'slam.launch.py')

    # map with slam while following the guide and recording the route
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'use_sim_time': 'false',
                'autostart': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(follow_launch)
        ),
        Node(
            package='tour_guide',
            executable='route_recorder',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'sample_period': 2.0,
                'min_distance': 0.20,
            }],
        ),
    ])
