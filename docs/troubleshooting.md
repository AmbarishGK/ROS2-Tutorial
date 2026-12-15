# Troubleshooting

Find your problem below. If it is not here, [open an issue](https://github.com/AmbarishGK/ROS2-Tutorial/issues) with the lesson, the step, the command you ran and the full error. The output of `ros2 doctor --report` helps too.

## Windows do not open

You run turtlesim, RViz or Gazebo and see an error like `could not connect to display` or `qt.qpa.xcb: could not connect to display`.

- **Linux:** run `xhost +local:docker` on your computer (not in the container), then try again. Run it after every reboot. Check that you started the container with `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`.
- **Windows:** run the `docker run` command from the Ubuntu (WSL) terminal, not PowerShell. Run `wsl --update` in PowerShell to get the latest WSLg.
- **macOS:** XQuartz must be running, with **Allow connections from network clients** ticked. Run `xhost + 127.0.0.1` in the macOS Terminal before starting the container.
- Test with something simple first. Inside the container run `xeyes`. If that window opens, the display works and the problem is 3D graphics (next section).

If you started the container with the wrong options, delete it and start again: `docker rm -f ros2-tutorial`, then the `docker run` command from [Setup](0_getting_started.md#step-3-start-the-container).

## RViz or Gazebo is black, crashes, or is very slow

These need 3D graphics (OpenGL).

- Run `glxinfo -B` in the container. `OpenGL renderer string` tells you what is drawing. `llvmpipe` means software drawing: it works but is slow.
- **Linux:** pass your GPU into the container with `--device /dev/dri`. With an NVIDIA card, install the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) and add `--gpus all`.
- Run Gazebo without its window: add `-s --headless-rendering` to `gz_args`, or `headless:=true` for the lesson launch files. Watch the robot in RViz instead.
- If RViz crashes on start, try `export LIBGL_ALWAYS_SOFTWARE=1` before `rviz2`.

## `Package '...' not found`

- You did not source the workspace in this terminal. Run `source ~/ros2_ws/install/setup.bash`.
- You built in the wrong folder. Run `colcon build` from `~/ros2_ws`, not from `src`.
- The build failed. Scroll up in the `colcon build` output for the first error.

## `No executable found`

The program is not registered. For Python packages, check `entry_points` in `setup.py`, rebuild, and source again. See [Lesson 3](3_create_package_pubsub.md#step-3-register-the-program).

## A topic shows up but no data arrives

- Check that publisher and subscriber agree on the name and type: `ros2 topic info -v /<topic>`.
- Check QoS in the same output. A `BEST_EFFORT` publisher and a `RELIABLE` subscriber do not connect. Sensor data is often best effort.
- In simulation, check that every node has `use_sim_time: true` and that `/clock` is published.

## `The passed service type is invalid` or `message type is invalid`

You are probably using a type name from an older ROS 2. The most common case: turtlesim types moved from `turtlesim/...` to `turtlesim_msgs/...` in Lyrical. Run `ros2 topic list -t` or `ros2 service list -t` to see the real type names.

## `ros2 bag record` says `unrecognized arguments`

Topic names now go after `--topics`: `ros2 bag record --topics /a /b`. See [Lesson 10](10_record_and_replay_rosbag2.md).

## `ros2 node list` or `topic list` is empty, or shows only some nodes

- Wait a second and run it again. Discovery takes a moment, especially right after starting nodes.
- Check that every terminal uses the same `ROS_DOMAIN_ID`: `echo $ROS_DOMAIN_ID`.
- Restart the ROS 2 daemon, which caches what it has seen: `ros2 daemon stop`, then run the command again.

## TF errors: `frame does not exist` or `extrapolation into the future`

- A frame is missing: check what should publish it with `ros2 run rqt_tf_tree rqt_tf_tree`.
- Extrapolation errors in simulation usually mean one node uses the wall clock and another uses simulation time. Set `use_sim_time: true` on all of them.

## Nav2 does not move the robot

- Set the starting pose with **2D Pose Estimate** first. Until then there is no `map` frame, and the planner and controller do not start.
- Set it within a minute of starting. If the terminal shows `Failed to activate`, goals are rejected: press ++ctrl+c++ and launch again.
- Check that the navigator is running: `ros2 lifecycle get /bt_navigator` should print `active [3]`.

## Docker build fails

- `no space left on device`: free disk space, or run `docker system prune` to remove old images and build cache.
- Network errors: run the build again. Downloads sometimes fail halfway.
