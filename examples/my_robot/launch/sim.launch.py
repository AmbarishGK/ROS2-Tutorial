"""
Start Gazebo with a small world, spawn the robot, and connect it to ROS 2.

Run: ros2 launch my_robot sim.launch.py
Options: rviz:=false  headless:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('my_robot')
    world = os.path.join(share, 'worlds', 'obstacles.sdf')
    urdf_file = os.path.join(share, 'urdf', 'simple_robot_with_sensors.urdf')
    bridge_config = os.path.join(share, 'config', 'bridge.yaml')
    with open(urdf_file) as f:
        robot_description = f.read()

    headless = LaunchConfiguration('headless')
    # -r: start the simulation running. -s: server only (no Gazebo window).
    gz_args = PythonExpression([
        "'-r ", world, "' + (' -s --headless-rendering' if '", headless,
        "' == 'true' else '')"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch',
            'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Open RViz'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo without a window'),
        gazebo,
        # Publishes the robot model on /robot_description and the link poses on /tf.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': True}],
        ),
        # Ask Gazebo to create the robot from the /robot_description topic.
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'simple_bot',
                       '-z', '0.06'],
            output='screen',
        ),
        # Pass topics between Gazebo and ROS 2 (see config/bridge.yaml).
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_config}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'sim.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
