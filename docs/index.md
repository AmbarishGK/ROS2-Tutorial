# ROS 2 Tutorial

Learn ROS 2 by doing. You start with a simulated turtle and finish with a robot that drives itself around a map.

Every command on this site was run and checked on **ROS 2 Lyrical Luth** (the newest long-term release, supported until May 2031) with **Gazebo Jetty**. An automatic test runs all the lessons again every week, so you can trust that the steps still work.

[Start with setup](0_getting_started.md){ .md-button .md-button--primary }
[Cheat sheet](CHEATSHEET.md){ .md-button }

## Who this is for

- You know basic Linux terminal commands (`cd`, `ls`, running a command).
- You can read a little Python. You do not need to be an expert.
- You have never used ROS, or you used ROS 1 or an older ROS 2 and want to catch up.

## What you need

- A computer with Linux, Windows 10/11, or macOS. Both Intel/AMD and ARM (Apple Silicon) work.
- About 15 GB of free disk space and 8 GB of RAM. Gazebo and Nav2 like more.
- Docker, or Ubuntu 26.04 if you prefer to install ROS 2 directly. The [setup page](0_getting_started.md) covers both.

## What you will learn

| # | Lesson | You will |
|---|--------|----------|
| 1 | [Nodes, topics, services and actions](1_nodes_topics_services.md) | Drive a turtle and look at how ROS programs talk to each other |
| 2 | [Parameters and launch files](2_parameters_and_launchfiles.md) | Change settings while a program runs and start many programs with one command |
| 3 | [Your first package](3_create_package_pubsub.md) | Write a Python publisher and subscriber and build them with colcon |
| 4 | [Writing services](4_services_and_actions.md) | Write a service server and client in Python |
| 5 | [TF2 and RViz](5_tf2_and_rviz2.md) | Publish coordinate frames and see them in 3D |
| 6 | [Describe a robot with URDF](6_urdf_robot_description.md) | Build a small two-wheeled robot model |
| 7 | [Gazebo basics](7_gazebo_empty_world_and_spawn.md) | Start the Gazebo simulator and put your robot in it |
| 8 | [Sensors and driving in Gazebo](8_gazebo_sensors_and_plugins.md) | Add a LiDAR, drive the robot, and bridge the data to ROS |
| 9 | [Navigation with Nav2](9_navigation_nav2.md) | Send a robot to a goal on a map and watch it plan a path |
| 10 | [Record and replay with rosbag2](10_record_and_replay_rosbag2.md) | Save data from a run and play it back |
| 11 | [Debugging tools](11_rqt_rviz_tf_debugging.md) | Use rqt, RViz, `ros2 doctor` and the TF tools to find problems |
| 12 | [Custom interfaces and lifecycle nodes](12_custom_interfaces_and_lifecycle.md) | Define your own message and service, and control a lifecycle node |
| 13 | [Many robots and networking](13_multi_robot_and_networking.md) | Run more than one robot with namespaces and keep networks apart with domain IDs |

Do the lessons in order. Each one takes about 20 to 40 minutes.

## How the lessons work

- Code blocks have a copy button in the top right corner.
- When a lesson says **Terminal 1** and **Terminal 2**, open a new terminal for each one. The [setup page](0_getting_started.md#open-more-terminals) shows how.
- Every lesson ends with a short recap and a few things to try on your own.
- All example code lives in the [`examples/`](https://github.com/AmbarishGK/ROS2-Tutorial/tree/main/examples) folder of the repository. The Docker image already has it built.

!!! tip "Stuck?"
    Check the [troubleshooting page](troubleshooting.md) first. If that does not help, [open an issue](https://github.com/AmbarishGK/ROS2-Tutorial/issues) and say which lesson and step you were on.

## Official documentation

This tutorial is a guided path. For full details, use the official docs:

- [ROS 2 Lyrical documentation](https://docs.ros.org/en/lyrical/)
- [Gazebo Jetty documentation](https://gazebosim.org/docs/jetty/)
- [Nav2 documentation](https://docs.nav2.org/)
