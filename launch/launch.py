from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wall_follower',
            executable='wall_finder.py',
            name='wall_finder',
            output='screen'
        ),
        Node(
            package='wall_follower',
            executable='odom_recorder.py',
            name='odom_recorder',
            output='screen'
        ),
        Node(
            package='wall_follower',
            executable='wall_following.py',
            name='wall_follower',
            output='screen'
        ),
    ])