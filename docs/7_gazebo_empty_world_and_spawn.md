# 7. Gazebo basics

**Gazebo** is a robot simulator. It simulates physics (gravity, friction, collisions) and sensors (cameras, LiDAR, IMU), so you can test code without a real robot. In this lesson you start Gazebo, put your robot from Lesson 6 into it, and look around.

!!! info "Before you start"
    Finish [Lesson 6](6_urdf_robot_description.md). You need **2 terminals**.

!!! note "Gazebo Classic is gone"
    Older tutorials use **Gazebo Classic** with commands like `gazebo`, `gazebo_ros` and `spawn_entity.py`. Gazebo Classic reached end of life in January 2025 and is not available for current ROS 2 releases. This tutorial uses the current **Gazebo** (the `gz` command). ROS 2 Lyrical is paired with **Gazebo Jetty**, and the `ros_gz` packages connect the two.

## Step 1: Start Gazebo

**Terminal 1:**

```bash
ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r empty.sdf"
```

The Gazebo window opens with an empty ground plane. `gz_args` are passed straight to the `gz sim` command:

- `empty.sdf` is a world file that comes with Gazebo. Worlds are written in **SDF**, a format like URDF that can also hold lights, ground and other objects.
- `-r` starts the simulation running. Without it, Gazebo starts paused and you press the play button at the bottom left.

??? tip "No Gazebo window? (macOS, virtual machines, slow computers)"
    Add `-s` to run only the simulation server, without the window:

    ```bash
    ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="-r -s --headless-rendering empty.sdf"
    ```

    Everything in this lesson still works. You just cannot see the 3D view. In Lesson 8 you will watch the robot in RViz instead.

## Step 2: Put the robot in the world

**Terminal 2:**

```bash
ros2 run ros_gz_sim create -file $(ros2 pkg prefix --share my_robot)/urdf/simple_robot.urdf -name simple_bot -z 0.06
```

```text title="Expected output (last line)"
[INFO] [...] [ros_gz_sim]: Entity creation successful.
```

The robot appears in the middle of the world. `-z 0.06` drops it from 6 cm up so the wheels start on the ground.

Gazebo reads URDF files directly and turns them into SDF. Run `ros2 run ros_gz_sim create --help` to see all options, for example `-x`, `-y` and `-Y` (yaw) to place the robot somewhere else.

## Step 3: Look around with the gz tool

Gazebo has its own command line tool and its own messaging system, separate from ROS 2.

```bash
gz model --list
```

```text title="Expected output"
Available models:
    - ground_plane
    - simple_bot
```

```bash
gz topic -l
```

You see Gazebo topics like `/clock` and `/world/empty/...`. Now compare with ROS 2:

```bash
ros2 topic list
```

The Gazebo topics are **not** there. Gazebo and ROS 2 do not share messages by themselves. In the next lesson you will connect them with a **bridge**.

## Step 4: Things to try in the Gazebo window

- Drag with the left mouse button to rotate the view. Scroll to zoom.
- Use the shapes in the top toolbar to drop a box or a sphere into the world.
- Click on the robot and look at the panels on the right for its pose and links.

Stop Gazebo with ++ctrl+c++ in Terminal 1.

## Recap

- Use the current Gazebo (`gz sim`), not Gazebo Classic.
- `ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="..."` starts Gazebo. `-r` runs it, `-s` hides the window.
- `ros2 run ros_gz_sim create -file <urdf> -name <name>` adds a robot.
- `gz model --list` and `gz topic -l` look inside Gazebo.

## Try it yourself

1. Spawn a second copy of the robot at x = 1 with `-x 1.0 -name simple_bot2`.
2. Try a different world that comes with Gazebo: `gz_args:="-r shapes.sdf"`.

**Next:** [Lesson 8: Sensors and driving in Gazebo](8_gazebo_sensors_and_plugins.md)
