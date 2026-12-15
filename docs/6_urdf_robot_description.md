# 6. Describe a robot with URDF

**URDF** (Unified Robot Description Format) is an XML file that describes a robot: its parts, how they are joined, their shapes, and their mass. RViz uses it to draw the robot, Gazebo uses it to simulate it, and TF2 uses it to know where every part is.

In this lesson you look at a small two-wheeled robot, see it in RViz, and turn its wheels with sliders. You will use the same robot in Gazebo in the next lessons.

!!! info "Before you start"
    Finish [Lesson 5](5_tf2_and_rviz2.md). You need **2 terminals**.

## The big idea

A URDF has two building blocks:

- A **link** is one rigid part, like the body or a wheel. It has a `visual` shape (what you see), a `collision` shape (what bumps into things), and `inertial` values (mass, for physics).
- A **joint** connects a parent link to a child link and says how the child can move.

| Joint type | Moves like | Our robot uses it for |
|------------|-----------|------------------------|
| `fixed` | Does not move | Caster ball, LiDAR |
| `continuous` | Spins forever | The two wheels |
| `revolute` | Turns between limits | (Robot arms, steering) |
| `prismatic` | Slides between limits | (Lifts, grippers) |

Our robot, `simple_robot`, looks like this:

```text
base_link            blue box, 0.40 m x 0.30 m
├── left_wheel_link  continuous, spins around y
├── right_wheel_link continuous, spins around y
├── caster_link      fixed, small ball at the front
└── lidar_link       fixed, grey cylinder on top
```

## Step 1: Read the file

??? example "examples/my_robot/urdf/simple_robot.urdf (click to open)"

    ```xml
    --8<-- "examples/my_robot/urdf/simple_robot.urdf"
    ```

A few things to notice:

- Every `<joint>` has an `<origin>`. That is where the child sits compared to the parent, in meters. The left wheel is at `xyz="-0.08 0.17 0"`: 8 cm back and 17 cm to the left.
- `<axis xyz="0 1 0"/>` says the wheel spins around its y axis.
- A cylinder points along z by default, so the wheel's `visual` is turned 90 degrees (`rpy="1.5708 0 0"`) to stand it up like a wheel.

Check the file for mistakes and print its tree:

```bash
check_urdf $(ros2 pkg prefix --share my_robot)/urdf/simple_robot.urdf
```

```text title="Expected output (start)"
robot name is: simple_robot
---------- Successfully Parsed XML ---------------
root Link: base_link has 4 child(ren)
```

## Step 2: See it in RViz

```bash
ros2 launch my_robot display.launch.py
```

RViz opens with the robot, and a small window called **Joint State Publisher** with a slider for each wheel. Move the sliders and the wheels turn.

Three nodes make this work:

```python title="examples/my_robot/launch/display.launch.py"
--8<-- "examples/my_robot/launch/display.launch.py"
```

1. **joint_state_publisher_gui** publishes the slider positions on `/joint_states`.
2. **robot_state_publisher** reads the URDF and the joint states, and publishes every link's frame on `/tf`. It also publishes the URDF itself on `/robot_description`.
3. **RViz** draws the **RobotModel** from `/robot_description` and the links where TF says they are.

## Step 3: Look at the result

**Terminal 2:**

```bash
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link left_wheel_link
```

The wheel frame is at `[-0.080, 0.170, 0.000]`, the same numbers as the joint's `<origin>` in the URDF. Move the slider and the rotation part changes.

!!! tip "Xacro for bigger robots"
    Real robot descriptions repeat a lot (two wheels, four legs). **Xacro** adds variables, math and macros to URDF, and is installed in the Docker image. Run `xacro my_robot.urdf.xacro > my_robot.urdf` to turn a xacro file into plain URDF. See the official [Xacro tutorial](https://docs.ros.org/en/lyrical/Developer-Tools/Build/Using-Xacro-to-Clean-Up-a-URDF-File/Using-Xacro-to-Clean-Up-a-URDF-File.html).

## Recap

- A URDF lists **links** (parts) and **joints** (how parts connect and move).
- `check_urdf` finds mistakes.
- `robot_state_publisher` turns the URDF and joint angles into TF frames.
- RViz's RobotModel display draws the robot.

## Try it yourself

1. Copy the URDF into your home folder, make the body red and longer, and run `check_urdf` on it.
2. Add a `camera_link` box at the front of `~/ros2_ws/src/my_robot/urdf/simple_robot.urdf` with a `fixed` joint. Rebuild with `cd ~/ros2_ws && colcon build --packages-select my_robot` and launch `display.launch.py` again.

**Next:** [Lesson 7: Gazebo basics](7_gazebo_empty_world_and_spawn.md)
