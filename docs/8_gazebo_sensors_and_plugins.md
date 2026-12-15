# 8. Sensors and driving in Gazebo

Now the robot gets a LiDAR and a drive system, and you connect Gazebo to ROS 2 so your ROS nodes can read the sensor and drive the robot. This is the same setup a real robot has, with Gazebo standing in for the hardware.

!!! info "Before you start"
    Finish [Lesson 7](7_gazebo_empty_world_and_spawn.md). You need **3 terminals**.

## The big idea

Gazebo adds behavior to a model with **systems** (plugins) and **sensors**. You add them to the URDF inside `<gazebo>` tags, which RViz ignores.

Gazebo and ROS 2 use different messaging systems, so a **bridge** (`ros_gz_bridge`) copies messages across:

```text
          Gazebo                 bridge                ROS 2
  LiDAR sensor  --/scan-->   gz to ROS   --/scan-->   RViz, your nodes
  DiffDrive     --/odom-->   gz to ROS   --/odom-->   your nodes
  DiffDrive     <-/cmd_vel-  ROS to gz   <-/cmd_vel-  teleop, Nav2
```

## Step 1: The robot with sensors

`simple_robot_with_sensors.urdf` is the robot from Lesson 6 plus this block at the end:

```xml title="examples/my_robot/urdf/simple_robot_with_sensors.urdf (end of file)"
--8<-- "examples/my_robot/urdf/simple_robot_with_sensors.urdf:122:177"
```

- The `gpu_lidar` sensor scans 360 degrees, 10 times a second, and publishes on the Gazebo topic `scan`. `gz_frame_id` sets the frame name in the messages to `lidar_link`, so RViz knows where the scan comes from.
- The **DiffDrive** system turns the two wheels when it gets a velocity command on `cmd_vel`, and publishes where it thinks the robot is on `odom` and `tf`.
- The **JointStatePublisher** system publishes the wheel angles, so `robot_state_publisher` can draw the wheels turning.

## Step 2: The bridge configuration

```yaml title="examples/my_robot/config/bridge.yaml"
--8<-- "examples/my_robot/config/bridge.yaml"
```

Each entry names the topic on both sides, the message type on both sides, and the direction. `/clock` matters: it carries the simulation time, and nodes with `use_sim_time: true` use it instead of the computer's clock.

## Step 3: Start everything

The launch file starts Gazebo with a small world (three boxes around the robot), `robot_state_publisher`, spawns the robot, starts the bridge, and opens RViz.

**Terminal 1:**

```bash
ros2 launch my_robot sim.launch.py
```

On macOS or a slow computer, skip the Gazebo window:

```bash
ros2 launch my_robot sim.launch.py headless:=true
```

In RViz you see the robot and red dots where the LiDAR hits the three boxes.

??? example "examples/my_robot/launch/sim.launch.py"

    ```python
    --8<-- "examples/my_robot/launch/sim.launch.py"
    ```

## Step 4: Read the sensors from ROS 2

**Terminal 2:**

```bash
ros2 topic list
```

You now see `/scan`, `/odom`, `/clock`, `/tf` and `/joint_states`.

```bash
ros2 topic echo /scan --once --field header
ros2 topic hz /scan
```

The scan's `frame_id` is `lidar_link`, and it arrives about 10 times a second.

## Step 5: Drive the robot

**Terminal 3:** drive with the keyboard:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keep Terminal 3 selected and press ++i++ to go forward, ++j++ / ++l++ to turn, and ++k++ to stop. The robot moves in Gazebo, and the LiDAR dots shift in RViz as it gets closer to the boxes.

Or send one command from Terminal 2:

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"
```

Watch the position change:

```bash
ros2 topic echo /odom --field pose.pose.position
```

## Step 6: Check the TF tree

```bash
ros2 run tf2_ros tf2_echo odom lidar_link
```

The chain is `odom -> base_link` (from Gazebo's DiffDrive, through the bridge) then `base_link -> lidar_link` (from `robot_state_publisher`). This full chain is exactly what Nav2 needs in the next lesson.

## Recap

- Sensors and systems go in `<gazebo>` blocks in the URDF.
- `ros_gz_bridge` copies topics between Gazebo and ROS 2, set up with a YAML file.
- Bridge `/clock` and set `use_sim_time: true` on ROS nodes in simulation.
- `teleop_twist_keyboard` publishes `/cmd_vel` from the keyboard.

## Try it yourself

1. Change the LiDAR to 720 samples and a 4 m range, rebuild `my_robot`, and see the difference in RViz.
2. Add a camera. Copy the sensor block, use `type="camera"`, and add a bridge entry for `sensor_msgs/msg/Image` and `gz.msgs.Image`. The [ros_gz_bridge README](https://github.com/gazebosim/ros_gz/tree/lyrical/ros_gz_bridge) lists all type pairs.

**Next:** [Lesson 9: Navigation with Nav2](9_navigation_nav2.md)
