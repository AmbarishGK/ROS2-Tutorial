"""
Publish a small TF tree: world -> base_link -> camera_link, plus a moving frame.

Run: ros2 launch my_first_pkg tf_demo.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('my_first_pkg'), 'rviz', 'tf_demo.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true', description='Open RViz'),
        # Static transforms never change, so they are published once.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_base',
            arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_camera',
            arguments=['--x', '0.2', '--z', '0.3', '--pitch', '0.3',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'camera_link'],
        ),
        # A dynamic transform that changes over time.
        Node(
            package='my_first_pkg',
            executable='frame_broadcaster',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
