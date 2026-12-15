# 10. Record and replay with rosbag2

**rosbag2** records messages from topics into a file called a **bag**, and plays them back later exactly as they happened. Use it to save a test drive, share data with a teammate, or test your code on the same data again and again without running the robot.

!!! info "Before you start"
    Finish [Lesson 9](9_navigation_nav2.md). You need **3 terminals**.

## Step 1: Record

**Terminal 1:**

```bash
ros2 run turtlesim turtlesim_node
```

**Terminal 2:** start recording two topics into a bag named `turtle_drive`:

```bash
ros2 bag record -o turtle_drive --topics /turtle1/cmd_vel /turtle1/pose
```

**Terminal 3:** drive the turtle for a few seconds:

```bash
ros2 run turtlesim turtle_teleop_key
```

Go back to Terminal 2 and press ++ctrl+c++ to stop recording.

!!! note "Topics need `--topics` now"
    Older tutorials write `ros2 bag record /topic1 /topic2`. In current ROS 2 the topic list goes after `--topics`. Other useful choices: `-a` to record every topic, `--services` and `--actions` to record those too, and `-e '<regex>'` to pick topics by name.

## Step 2: Look at the bag

A bag is a folder:

```bash
ros2 bag info turtle_drive
```

```text title="Expected output (shortened)"
Files:             0_turtle_drive_2026_12_15-19_15_17.mcap
Bag size:          30.6 KiB
Storage id:        mcap
ROS Distro:        lyrical
Duration:          5.056847055s
Messages:          321
Topic information: Topic: /turtle1/cmd_vel | Type: geometry_msgs/msg/Twist | Count: 4 | Serialization Format: cdr
                   Topic: /turtle1/pose | Type: turtlesim_msgs/msg/Pose | Count: 317 | Serialization Format: cdr
```

The default file format is **MCAP**. You can open MCAP files in other tools too, such as [Foxglove](https://foxglove.dev/).

## Step 3: Play it back

Close turtlesim (++ctrl+c++ in Terminal 1) and start it again, so the turtle is back in the middle. Stop the teleop in Terminal 3.

**Terminal 2:** play back only the velocity commands:

```bash
ros2 bag play turtle_drive --topics /turtle1/cmd_vel
```

The turtle drives the same path as before, with no keyboard. We left out `/turtle1/pose`, because turtlesim publishes its own pose and two sources would fight.

Useful play options:

| Option | Does |
|--------|------|
| `-r 2.0` | Play twice as fast |
| `-l` | Loop forever |
| `--clock` | Publish `/clock` from the bag, for nodes that use `use_sim_time` |
| ++space++ while playing | Pause and resume |

## Step 4: Record a robot run

Bags shine with real sensor data. Start the Gazebo simulation from Lesson 8:

```bash
ros2 launch my_robot sim.launch.py
```

In another terminal, record everything a navigation or mapping tool would need:

```bash
ros2 bag record -o robot_run --topics /scan /odom /tf /tf_static /joint_states /cmd_vel /clock
```

Drive the robot around with `teleop_twist_keyboard`, then stop recording. Later, without Gazebo, play it back and look at it in RViz:

```bash
ros2 bag play robot_run --clock
```

```bash
rviz2
```

In RViz set **Fixed Frame** to `odom`, and add a **LaserScan** display on `/scan` and a **TF** display.

## Recap

- `ros2 bag record -o <name> --topics ...` records. `-a` records everything.
- `ros2 bag info` shows what is inside. The default format is MCAP.
- `ros2 bag play` replays. Use `--topics` to choose, `-r` for speed, `--clock` for simulation time.

## Try it yourself

1. Record turtlesim with `-a`, then play with `-r 0.5` and watch with `ros2 topic echo /turtle1/cmd_vel`.
2. Play `turtle_drive` with `-l` and leave it running. Does the turtle drive the same path every time? Why not?

**Next:** [Lesson 11: Debugging tools](11_rqt_rviz_tf_debugging.md)
