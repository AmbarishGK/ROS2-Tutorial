# Cheat sheet

The commands from the lessons on one page. Replace words in `<angle brackets>` with your own names.

## Docker

| Task | Command |
|------|---------|
| Build the image | `docker build -f docker/Dockerfile -t ros2-tutorial .` |
| Start the container the first time | See [Setup](0_getting_started.md#step-3-start-the-container) |
| Get back into it later | `docker start -ai ros2-tutorial` |
| Open another terminal | `docker exec -it ros2-tutorial bash` |
| Copy a file out | `docker cp ros2-tutorial:/home/ros/<file> .` |
| Delete the container | `docker rm -f ros2-tutorial` |

## Workspace and packages

```bash
cd ~/ros2_ws/src
ros2 pkg create <name> --build-type ament_python --dependencies rclpy std_msgs --license MIT
ros2 pkg create <name> --build-type ament_cmake --license MIT   # C++ or interfaces

cd ~/ros2_ws
colcon build                                  # build everything
colcon build --packages-select <name>         # build one package
colcon build --symlink-install                # Python edits work without rebuilding
source install/setup.bash                     # after each build that adds something
colcon test && colcon test-result --verbose   # run tests

rosdep install --from-paths src -y --ignore-src   # install missing dependencies
```

## Nodes and launch

```bash
ros2 run <package> <program>
ros2 run <package> <program> --ros-args -p <param>:=<value> -r <old>:=<new> -r __ns:=/<namespace>
ros2 launch <package> <file>.launch.py <arg>:=<value>
ros2 launch <package> <file>.launch.py --show-args
ros2 node list
ros2 node info /<node>
```

## Topics

```bash
ros2 topic list -t
ros2 topic info -v /<topic>
ros2 topic echo /<topic> [--once] [--field <name>]
ros2 topic hz /<topic>
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}}"
ros2 interface show <package>/msg/<Type>
```

## Services and actions

```bash
ros2 service list -t
ros2 service call /<service> <package>/srv/<Type> "{<field>: <value>}"
ros2 action list -t
ros2 action send_goal /<action> <package>/action/<Type> "{<field>: <value>}" --feedback
```

## Parameters

```bash
ros2 param list /<node>
ros2 param get /<node> <param>
ros2 param set /<node> <param> <value>
ros2 param describe /<node> <param>
ros2 param dump /<node> > params.yaml
ros2 run <package> <program> --ros-args --params-file params.yaml
```

## TF

```bash
ros2 run tf2_ros tf2_echo <parent> <child>
ros2 run tf2_tools view_frames
ros2 run rqt_tf_tree rqt_tf_tree
ros2 run tf2_ros static_transform_publisher --x 0.1 --z 0.2 --yaw 1.57 --frame-id <parent> --child-frame-id <child>
```

## Bags

```bash
ros2 bag record -o <name> --topics /<topic1> /<topic2>
ros2 bag record -o <name> -a          # every topic
ros2 bag info <name>
ros2 bag play <name> [-r 2.0] [-l] [--clock] [--topics /<topic>]
```

## Gazebo

```bash
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"                     # with window
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r -s --headless-rendering empty.sdf"  # no window
ros2 run ros_gz_sim create -file <robot.urdf> -name <name> -z 0.1
ros2 run ros_gz_bridge parameter_bridge /<topic>@<ros_type>@<gz_type>
gz model --list
gz topic -l
```

## Lifecycle

```bash
ros2 lifecycle nodes
ros2 lifecycle get /<node>
ros2 lifecycle list /<node>
ros2 lifecycle set /<node> configure | activate | deactivate | cleanup | shutdown
```

## Debugging

```bash
ros2 doctor [--report]
ros2 run rqt_graph rqt_graph
ros2 run rqt_plot rqt_plot /<topic>/<field>
ros2 run rqt_console rqt_console
rviz2 [-d <config>.rviz]
```

## Environment variables

| Variable | Does |
|----------|------|
| `ROS_DOMAIN_ID=<0-101>` | Only talk to nodes with the same number |
| `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | Only talk to nodes on this computer |
| `ROS_STATIC_PEERS='<ip>;<ip>'` | Also look for nodes on these computers |
| `RCUTILS_COLORIZED_OUTPUT=0` | Turn off colors in log output |
