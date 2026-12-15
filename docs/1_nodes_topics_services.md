# 1. Nodes, topics, services and actions

In this lesson you start a small simulator called **turtlesim**, drive the turtle, and use the `ros2` command line tool to look at how the parts of a ROS 2 system talk to each other.

!!! info "Before you start"
    Finish the [setup](0_getting_started.md). You need **3 terminals** inside the container.

## The big idea

A ROS 2 system is made of small programs called **nodes**. Each node does one job, for example reading a camera or driving the wheels. Nodes talk to each other in three ways:

| Way | Works like | Example |
|-----|-----------|---------|
| **Topic** | A radio station. One node publishes messages, any number of nodes listen. | A LiDAR publishes scans on `/scan` |
| **Service** | A function call. Send a request, wait for one reply. | "Spawn a new turtle at (2, 2)" |
| **Action** | A long task with progress updates. You can also cancel it. | "Drive to the kitchen" |

## Step 1: Start turtlesim

**Terminal 1:**

```bash
ros2 run turtlesim turtlesim_node
```

A window with a turtle opens. `ros2 run <package> <program>` starts one node.

**Terminal 2:** start a node that reads your keyboard:

```bash
ros2 run turtlesim turtle_teleop_key
```

Click on Terminal 2 and use the arrow keys. The turtle moves.

## Step 2: Look at the nodes

**Terminal 3:**

```bash
ros2 node list
```

```text title="Expected output"
/teleop_turtle
/turtlesim
```

Get details about one node: what it publishes, what it listens to, and which services and actions it offers.

```bash
ros2 node info /turtlesim
```

## Step 3: Topics

List all topics, with their message types:

```bash
ros2 topic list -t
```

You will see `/turtle1/cmd_vel [geometry_msgs/msg/Twist]` and `/turtle1/pose [turtlesim_msgs/msg/Pose]` among others.

Watch the turtle's position as you drive it (press ++ctrl+c++ to stop):

```bash
ros2 topic echo /turtle1/pose
```

See how often a topic is published:

```bash
ros2 topic hz /turtle1/pose
```

About 62 messages per second.

Find out what a message looks like inside:

```bash
ros2 interface show geometry_msgs/msg/Twist
```

Now send a message yourself. This makes the turtle drive in a curve:

```bash
ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
```

Leave out `--once` and add `--rate 1` to keep sending it once per second.

## Step 4: Services

```bash
ros2 service list -t
```

Call the `/spawn` service to add a second turtle:

```bash
ros2 service call /spawn turtlesim_msgs/srv/Spawn "{x: 2.0, y: 2.0, theta: 0.2, name: 'turtle2'}"
```

```text title="Expected output"
requester: making request: turtlesim_msgs.srv.Spawn_Request(x=2.0, y=2.0, theta=0.2, name='turtle2')

response:
turtlesim_msgs.srv.Spawn_Response(name='turtle2')
```

!!! note "Older tutorials say `turtlesim/srv/Spawn`"
    Since ROS 2 Lyrical, turtlesim's message, service and action types live in a separate package called `turtlesim_msgs`. If you copy a command from an older tutorial and get `The passed service type is invalid`, change `turtlesim/` to `turtlesim_msgs/`.

## Step 5: Actions

```bash
ros2 action list -t
```

The turtle has an action called `/turtle1/rotate_absolute`. Send it a goal to turn and face up (1.57 radians), and ask to see progress:

```bash
ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute "{theta: 1.57}" --feedback
```

You will see feedback messages with `remaining` getting smaller, then `Goal finished with status: SUCCEEDED`.

## Step 6: See the whole picture

```bash
ros2 run rqt_graph rqt_graph
```

This opens a window that draws nodes as ovals and topics as arrows. Close it when you are done, and stop the nodes in Terminals 1 and 2 with ++ctrl+c++.

## Recap

- A **node** is one running program. `ros2 run` starts one, `ros2 node list` shows them.
- **Topics** stream data. Use `ros2 topic list`, `echo`, `hz` and `pub`.
- **Services** answer one request. Use `ros2 service list` and `call`.
- **Actions** run long tasks with feedback. Use `ros2 action list` and `send_goal`.
- `ros2 interface show` tells you what any message, service or action contains.

## Try it yourself

1. Spawn a third turtle, then drive it by publishing to its own `cmd_vel` topic.
2. Call the `/turtle1/set_pen` service to change the pen color. Use `ros2 service type` and `ros2 interface show` to find out what to send.

**Next:** [Lesson 2: Parameters and launch files](2_parameters_and_launchfiles.md)
