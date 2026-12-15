# 11. Debugging tools

When something does not work, the problem is usually one of these: a node is not running, a topic name does not match, messages arrive too slowly, or a TF frame is missing. This lesson collects the tools that find each problem fast.

!!! info "Before you start"
    Finish [Lesson 10](10_record_and_replay_rosbag2.md). You need **3 terminals**.

Start something to look at. **Terminal 1:**

```bash
ros2 launch my_first_pkg tf_demo.launch.py
```

**Terminal 2:**

```bash
ros2 run turtlesim turtlesim_node
```

## Is everything set up? `ros2 doctor`

**Terminal 3:**

```bash
ros2 doctor
```

It checks your ROS 2 install, network and running topics, and ends with `All ... checks passed` or a list of warnings. `ros2 doctor --report` prints everything it knows: your ROS version, network interfaces, and the nodes, topics and actions it can see. Attach that report when you ask someone for help.

## Who talks to whom? `rqt_graph`

```bash
ros2 run rqt_graph rqt_graph
```

Nodes are ovals, topics are boxes, arrows show who publishes and who subscribes. Click the refresh button at the top left after you start new nodes. Look for:

- A subscriber with no arrow coming in: nobody publishes the topic it listens to. Often a typo or a missing namespace.
- Two topics that should be one, like `/cmd_vel` and `/robot1/cmd_vel`.

## Is the data right? Topic tools and `rqt_plot`

The command line tools from Lesson 1 answer most questions:

| Question | Command |
|----------|---------|
| Does the topic exist, and what type is it? | `ros2 topic list -t` |
| Who publishes and who subscribes? | `ros2 topic info -v /turtle1/pose` |
| Is data arriving, and how fast? | `ros2 topic hz /turtle1/pose` |
| What does one message look like? | `ros2 topic echo /turtle1/pose --once` |
| Just one field? | `ros2 topic echo /turtle1/pose --field x` |

`ros2 topic info -v` also shows each side's **QoS** settings. If a publisher is `BEST_EFFORT` and a subscriber asks for `RELIABLE`, they will not connect, and this is where you see it.

To watch numbers change over time, plot them:

```bash
ros2 run rqt_plot rqt_plot /turtle1/pose/x /turtle1/pose/y
```

Drive the turtle with `ros2 run turtlesim turtle_teleop_key` in another terminal and watch the lines move.

## What are nodes saying? `rqt_console`

```bash
ros2 run rqt_console rqt_console
```

This collects log messages from every node (they all go to the `/rosout` topic), and lets you filter by node or by level: debug, info, warn, error, fatal. Run something that complains, for example drive the turtle into a wall, and watch the warnings appear.

Change a node's log level when you start it, to see more detail:

```bash
ros2 run turtlesim turtlesim_node --ros-args --log-level debug
```

## Where are things? TF tools

| Question | Tool |
|----------|------|
| Show the whole tree | `ros2 run rqt_tf_tree rqt_tf_tree` (live window) or `ros2 run tf2_tools view_frames` (PDF) |
| Where is frame B seen from frame A? | `ros2 run tf2_ros tf2_echo A B` |
| Is a frame missing or old? | `tf2_echo` prints `frame does not exist` or an extrapolation error |

The most common TF problems:

- **A frame is missing.** Something that should publish it is not running, often `robot_state_publisher` or a static transform.
- **Two parents.** Two nodes publish the same child frame. The tree view shows it jumping between parents.
- **Time mismatch in simulation.** One node uses simulation time and another uses the wall clock. Set `use_sim_time: true` on every node when you use Gazebo or play a bag with `--clock`.

## Look at everything together: RViz

```bash
rviz2
```

RViz is the place to check that data makes sense in space: does the LiDAR scan line up with the walls, is the camera pointing the right way. Tips:

- Set **Fixed Frame** first. If it says `No tf data` or turns red, that frame does not exist yet.
- A display with an error shows a red or yellow status. Click the triangle next to it to read why.
- **File > Save Config As** saves your displays to a `.rviz` file, and `rviz2 -d my_config.rviz` opens it again. The launch files in this tutorial do this.

## Recap

- `ros2 doctor` checks the setup. `--report` is good to share when asking for help.
- `rqt_graph` shows connections. `ros2 topic info -v` shows QoS problems.
- `rqt_plot` plots values. `rqt_console` collects logs. `--log-level debug` shows more.
- `rqt_tf_tree`, `view_frames` and `tf2_echo` find TF problems.
- RViz shows whether the data makes sense in space.

## Try it yourself

1. Start the listener from Lesson 3 with a typo: `ros2 run my_first_pkg listener --ros-args -r chatter:=chater`. Start the talker. Find the problem with `rqt_graph` and with `ros2 topic list`.
2. Run `rqt` on its own. It is one window that can hold all the rqt plugins. Find the **Topic Monitor** and **Service Caller** plugins in the **Plugins** menu.

**Next:** [Lesson 12: Custom interfaces and lifecycle nodes](12_custom_interfaces_and_lifecycle.md)
