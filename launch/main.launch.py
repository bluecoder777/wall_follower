from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wall_follower',
            executable='navigation_logic',
            name='navigation_logic',
            output='screen'
        ),
        Node(
            package='wall_follower',
            executable='path_tracker',
            name='path_tracker',
            output='screen'
        ),
        Node(
            package='wall_follower',
            executable='hazard_detector',
            name='hazard_detector',
            output='screen'
        ),
    ])