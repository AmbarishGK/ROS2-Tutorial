# 5. TF2 and RViz

A robot has many parts: the base, the wheels, a camera, a LiDAR. Each one has its own **coordinate frame**. **TF2** is the ROS 2 library that keeps track of where each frame is compared to the others, so any node can ask "where is the camera, seen from the robot base?". **RViz** shows frames and sensor data in 3D.

!!! info "Before you start"
    Finish [Lesson 4](4_services_and_actions.md). You need **2 terminals**, and windows must open (see [setup](0_getting_started.md#check-that-everything-works)).

## The big idea

Frames are joined in a tree. Each frame has one parent, and a **transform** says how to move from the parent to the child: a shift (x, y, z in meters) and a rotation.

```text
world
└── base_link            (the robot body)
    ├── camera_link      (fixed: 0.2 m ahead, 0.3 m up, tilted down)
    └── orbit            (moves: circles around the robot)
```

There are two kinds of transforms:

- **Static**: never changes, like a camera bolted to the robot. Published once.
- **Dynamic**: changes over time, like a wheel turning or the robot moving. Published many times per second.

## Step 1: Run the demo

The example launch file publishes the tree above. Two static transforms come from the `static_transform_publisher` tool, and the moving `orbit` frame comes from a small Python node.

```python title="examples/my_first_pkg/launch/tf_demo.launch.py"
--8<-- "examples/my_first_pkg/launch/tf_demo.launch.py"
```

**Terminal 1:**

```bash
ros2 launch my_first_pkg tf_demo.launch.py
```

RViz opens with the **TF** display on. You see three fixed sets of axes and one that circles around. Red is x, green is y, blue is z.

!!! tip "Find your way around RViz"
    - **Fixed Frame** (top of the left panel) is the frame everything is drawn in. It is set to `world`.
    - Click **Add** at the bottom left to add more displays.
    - Drag with the left mouse button to rotate the view, scroll to zoom.

## Step 2: Ask for a transform

**Terminal 2:**

```bash
ros2 run tf2_ros tf2_echo base_link camera_link
```

```text title="Expected output"
At time 0.0
- Translation: [0.200, 0.000, 0.300]
- Rotation: in Quaternion (xyzw) [0.000, 0.149, 0.000, 0.989]
- Rotation: in RPY (radian) [0.000, 0.300, 0.000]
- Rotation: in RPY (degree) [0.000, 17.189, 0.000]
```

The first line may say `Waiting for transform ... frame does not exist`. That is normal for the first second while TF2 collects data. Press ++ctrl+c++, then try the moving frame:

```bash
ros2 run tf2_ros tf2_echo base_link orbit
```

The translation changes every second.

!!! note "Quaternions"
    TF2 stores rotations as **quaternions** (x, y, z, w). They avoid problems that roll, pitch and yaw have, but they are hard to read. `tf2_echo` prints both forms. When you publish a static transform you can give either one: `--roll --pitch --yaw` or `--qx --qy --qz --qw`.

## Step 3: Draw the whole tree

```bash
ros2 run tf2_tools view_frames
```

This listens for 5 seconds and writes a PDF named like `frames_2026-12-15_19.11.19.pdf` in the current folder. It shows each frame, its parent, and how often it is updated. To see it on your computer from Docker, copy it out (run this on your computer, not inside the container):

```bash
docker cp ros2-tutorial:/home/ros/frames_<date>.pdf .
```

## Step 4: Publish your own static transform

Add a LiDAR frame on top of the robot, without stopping the demo:

```bash
ros2 run tf2_ros static_transform_publisher --x 0.1 --z 0.4 --frame-id base_link --child-frame-id lidar_link
```

A new set of axes appears in RViz. Arguments you leave out are zero.

## How a dynamic frame is published

```python title="examples/my_first_pkg/my_first_pkg/frame_broadcaster.py"
--8<-- "examples/my_first_pkg/my_first_pkg/frame_broadcaster.py"
```

Each message says: at this time, `orbit` is here compared to `base_link`. The time stamp matters, because TF2 can answer "where was it 0.1 seconds ago?" too.

## Recap

- Every part of a robot has a frame. Frames form a tree with one parent each.
- `static_transform_publisher` publishes fixed transforms. Code uses `TransformBroadcaster` for moving ones.
- `tf2_echo` prints one transform. `view_frames` draws the tree.
- RViz shows frames and data. **Fixed Frame** sets the point of view.

## Try it yourself

1. Change the Fixed Frame in RViz to `orbit`. What happens, and why?
2. Run the frame broadcaster with a bigger circle: `ros2 run my_first_pkg frame_broadcaster --ros-args -p radius:=2.0` (stop the launch file first, and start the two static publishers by hand).

**Next:** [Lesson 6: Describe a robot with URDF](6_urdf_robot_description.md)
