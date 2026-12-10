from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # just tracker and follow here
    # we used this by itself for testing while putting
    # together the marker tracker and follow node, now
    # teach.launch.py includes it to do the following
    return LaunchDescription([
        Node(
            package='tour_guide',
            executable='marker_tracker',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'marker_size': 0.161925,
                'correct_preview_crop': True,
            }],
        ),
        Node(
            package='tour_guide',
            executable='follow_node',
            output='screen',
            parameters=[{'use_sim_time': False}],
        ),
    ])
