import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ------------------------------------------------------------------
    # Paths
    # ------------------------------------------------------------------
    aiil_rosbot_demo_share = get_package_share_directory('aiil_rosbot_demo')
    find_object_launch_path = os.path.join(
        aiil_rosbot_demo_share, 'launch', 'find_object_2d_robot.launch.py'
    )

    # Default training-images location.
    # The professor's convention is par_coursework/objects_example (or similar).
    # Override at launch time with: objects_path:=/absolute/path/to/objects
    default_objects_path = os.path.expanduser(
        '~/aiil_workspace/humble_workspace/src/par_coursework/objects'
    )

    # ------------------------------------------------------------------
    # Launch arguments
    # ------------------------------------------------------------------
    declare_objects_path = DeclareLaunchArgument(
        'objects_path',
        default_value=default_objects_path,
        description='Folder containing find_object_2d template images (1.png .. 12.png, 99.png)'
    )

    declare_find_object_gui = DeclareLaunchArgument(
        'find_object_gui',
        default_value='false',
        description='Launch the find_object_2d GUI (useful for training, off during demo)'
    )

    # ------------------------------------------------------------------
    # Included: find_object_2d + best-effort repeater
    # ------------------------------------------------------------------
    find_object_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(find_object_launch_path),
        launch_arguments={
            'gui': LaunchConfiguration('find_object_gui'),
            'objects_path': LaunchConfiguration('objects_path'),
        }.items()
    )

    # ------------------------------------------------------------------
    # Your three SNC nodes
    # ------------------------------------------------------------------
    navigation_logic_node = Node(
        package='wall_follower',
        executable='navigation_logic',
        name='navigation_logic',
        output='screen'
    )

    path_tracker_node = Node(
        package='wall_follower',
        executable='path_tracker',
        name='path_tracker',
        output='screen'
    )

    hazard_detector_node = Node(
        package='wall_follower',
        executable='hazard_detector',
        name='hazard_detector',
        output='screen'
    )

    # ------------------------------------------------------------------
    # Assemble
    # ------------------------------------------------------------------
    return LaunchDescription([
        declare_objects_path,
        declare_find_object_gui,
        find_object_launch,
        navigation_logic_node,
        path_tracker_node,
        hazard_detector_node,
    ])