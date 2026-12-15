# 9. Navigation with Nav2

**Nav2** is the ROS 2 navigation system. You give it a map and a goal, and it works out where the robot is, plans a path around obstacles, and drives there. In this lesson you run Nav2 with a simulated TurtleBot 3 and send it to goals, first by clicking in RViz and then from the command line.

!!! info "Before you start"
    Finish [Lesson 8](8_gazebo_sensors_and_plugins.md). You need **2 terminals**. Nav2 and Gazebo together are heavy: close other programs, and expect the first start to take a minute.

## The big idea

Nav2 is a set of nodes that work together:

| Part | Job |
|------|-----|
| **Map server** | Loads a saved map of the building |
| **AMCL** | Works out where the robot is on the map by matching LiDAR scans to it (localization) |
| **Planner** | Finds a path from the robot to the goal |
| **Controller** | Follows the path and sends `/cmd_vel` |
| **Costmaps** | Grids that mark obstacles, from the map and from live sensor data |
| **BT Navigator** | Runs the whole job as a **behavior tree** and offers the `navigate_to_pose` action |

Nav2 needs this TF chain: `map -> odom -> base_link`. You built `odom -> base_link` in Lesson 8. AMCL adds `map -> odom` once it knows where the robot is.

## Step 1: Start the simulation and Nav2

**Terminal 1:**

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
```

This starts Gazebo with the TurtleBot 3 world, the robot, all Nav2 nodes, and RViz. `headless:=False` shows the Gazebo window. Leave it out (on macOS or a slow computer) to run Gazebo without a window. RViz still opens.

Wait until RViz shows the map. The terminal prints `Managed nodes are active` once the map server and AMCL are ready. The rest of Nav2 (planner, controller, navigator) waits for Step 2, so go on to it straight away.

## Step 2: Tell the robot where it is

At first the robot does not know where it is on the map, so RViz shows errors about the `map` frame. The robot starts at the left of the map, a little below the middle, facing right.

1. Click **2D Pose Estimate** in the top toolbar of RViz.
2. Click on the map where the robot is, hold, drag to the right to show which way it faces, and let go.

A cloud of small green arrows appears around the robot. These are AMCL's guesses. The map, the costmaps (colored areas around walls) and the robot model now line up, and the terminal prints `Managed nodes are active` a second time. Now all of Nav2 is running.

You can also set the starting pose from the command line instead of clicking. This does the same as **2D Pose Estimate** for the default start position:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}"
```

!!! warning "Do this within a minute"
    The costmaps need to know where the robot is on the map before they can start, and they wait up to 60 seconds for it. If you are slower, the terminal shows `Failed to activate` and goals are rejected. Press ++ctrl+c++ in Terminal 1 and start again from Step 1.

## Step 3: Send a goal in RViz

1. Click **Nav2 Goal** in the toolbar.
2. Click somewhere open on the map and drag to set the direction the robot should face at the end.

The planner draws a path and the robot drives along it, in RViz and in Gazebo. The green arrows shrink as AMCL gets more sure of the position.

## Step 4: Send a goal from the command line

Navigation is an action, so you can send a goal with the tool from Lesson 1.

**Terminal 2:**

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -1.0, y: -0.5}, orientation: {w: 1.0}}}}" --feedback
```

The feedback shows `distance_remaining` going down. At the end you see `Goal finished with status: SUCCEEDED`.

!!! warning "Always set the frame"
    `header: {frame_id: map}` says the goal position is in map coordinates. Without it, the goal has no frame and Nav2 may reject it or read it wrong.

## Step 5: Look inside

```bash
ros2 node list
ros2 lifecycle get /bt_navigator
ros2 action list
```

Nav2 nodes are **lifecycle nodes**. They start `unconfigured` and are moved to `active` in order by a lifecycle manager. You will control a lifecycle node yourself in [Lesson 12](12_custom_interfaces_and_lifecycle.md).

## Using Nav2 with your own robot

To run Nav2 on the robot from Lesson 8 you need a map of its world (made with a SLAM tool like `slam_toolbox`) and a parameter file that matches the robot's size and topics. That is a bigger project. The official [Nav2 first-time robot setup guide](https://docs.nav2.org/configuration_and_development/first_time_robot_setup_guide/) walks through it step by step.

## Recap

- Nav2 = map server + AMCL + planner + controller + costmaps + behavior tree.
- It needs `map -> odom -> base_link` in TF. AMCL provides `map -> odom` once you give it a starting pose.
- Send goals with **Nav2 Goal** in RViz or the `navigate_to_pose` action.
- Goal poses need `header.frame_id: map`.

## Try it yourself

1. Send a goal behind an obstacle and watch the planner go around it.
2. Run the larger TurtleBot 4 depot demo: `ros2 launch nav2_bringup tb4_simulation_launch.py headless:=False`. Set the starting pose first, as in Step 2.

**Next:** [Lesson 10: Record and replay with rosbag2](10_record_and_replay_rosbag2.md)
