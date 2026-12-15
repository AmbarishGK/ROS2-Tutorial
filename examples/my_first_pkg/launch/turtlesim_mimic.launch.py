"""
Start two turtlesim windows. The second turtle copies the first one.

Run: ros2 launch my_first_pkg turtlesim_mimic.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('my_first_pkg'), 'config', 'turtlesim.yaml')

    return LaunchDescription([
        # The leader. Its colors come from the YAML parameter file.
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            namespace='turtlesim1',
            name='sim',
            parameters=[params],
        ),
        # The follower. Parameters can also be set inline.
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            namespace='turtlesim2',
            name='sim',
            parameters=[{'background_r': 30, 'background_g': 30,
                         'background_b': 30}],
        ),
        # mimic reads one turtle's pose and drives the other turtle.
        Node(
            package='turtlesim',
            executable='mimic',
            name='mimic',
            remappings=[
                ('/input/pose', '/turtlesim1/turtle1/pose'),
                ('/output/cmd_vel', '/turtlesim2/turtle1/cmd_vel'),
            ],
        ),
    ])
