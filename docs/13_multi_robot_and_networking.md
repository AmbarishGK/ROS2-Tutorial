# 13. Many robots and networking

ROS 2 nodes find each other on their own (this is called **discovery**). That is great on one robot and a problem with many: two robots both publishing `/cmd_vel` would drive each other. This lesson shows how to keep robots apart with **namespaces**, how to keep whole groups apart with **domain IDs**, and how to connect two computers.

!!! info "Before you start"
    Finish [Lesson 12](12_custom_interfaces_and_lifecycle.md). You need **3 terminals**.

## Part 1: Namespaces

A namespace puts a prefix in front of a node's names, so `turtle1/cmd_vel` becomes `/robot1/turtle1/cmd_vel`.

**Terminal 1:**

```bash
ros2 run turtlesim turtlesim_node --ros-args -r __ns:=/robot1
```

**Terminal 2:**

```bash
ros2 run turtlesim turtlesim_node --ros-args -r __ns:=/robot2
```

**Terminal 3:**

```bash
ros2 node list
ros2 topic list
```

```text title="Expected output (part)"
/robot1/turtlesim
/robot2/turtlesim
...
/robot1/turtle1/cmd_vel
/robot2/turtle1/cmd_vel
```

Drive only robot 2:

```bash
ros2 topic pub --once /robot2/turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"
```

To drive robot 1 with the keyboard, remap the teleop node into the same namespace:

```bash
ros2 run turtlesim turtle_teleop_key --ros-args -r __ns:=/robot1
```

!!! tip "Relative and absolute names"
    Names without a leading `/` (like `turtle1/cmd_vel`) are **relative** and get the namespace added. Names with a leading `/` (like `/tf`) are **absolute** and do not. That is why most robot code uses relative names: it then works in any namespace. In launch files, set `namespace=` on a `Node`, as in [Lesson 2](2_parameters_and_launchfiles.md#step-4-a-launch-file).

Stop all three terminals.

## Part 2: Domain IDs

A **domain ID** is a number from 0 to 101 that splits ROS 2 into separate networks. Nodes only see nodes with the same domain ID. The default is 0. Use this in a lab or classroom where everyone is on the same Wi-Fi, so you do not see each other's robots.

**Terminal 1:**

```bash
export ROS_DOMAIN_ID=7
ros2 run demo_nodes_cpp talker
```

**Terminal 2:** same domain, so you see the messages:

```bash
export ROS_DOMAIN_ID=7
ros2 topic echo /chatter
```

**Terminal 3:** different domain, so you see nothing:

```bash
export ROS_DOMAIN_ID=8
ros2 topic list
```

Only `/parameter_events` and `/rosout` are listed, which every ROS 2 program has. `export` only lasts for that terminal. To set your domain for good, add the line to `~/.bashrc`.

## Part 3: Limit how far discovery reaches

`ROS_AUTOMATIC_DISCOVERY_RANGE` sets how far nodes look for each other:

| Value | Nodes find each other |
|-------|----------------------|
| `SUBNET` (default) | On the same local network |
| `LOCALHOST` | Only on the same computer |
| `OFF` | Not at all, unless listed in `ROS_STATIC_PEERS` |

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

This is the safest choice when you work alone on a shared network. To also reach one specific other computer, list it in `ROS_STATIC_PEERS`, for example `export ROS_STATIC_PEERS='192.168.1.20'`. More details: [Improved dynamic discovery](https://docs.ros.org/en/lyrical/Developer-Tools/Launch/Improved-Dynamic-Discovery.html).

!!! note "Older tutorials"
    `ROS_LOCALHOST_ONLY=1` is the old way to do this. Use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` instead.

## Part 4: Two computers

To connect a laptop and a robot (or two laptops):

1. Put both on the same network.
2. Use the same `ROS_DOMAIN_ID` on both, and keep `ROS_AUTOMATIC_DISCOVERY_RANGE` at `SUBNET` (or use `ROS_STATIC_PEERS`).
3. Start a talker on one and a listener on the other:

```bash
ros2 run demo_nodes_cpp talker      # on computer A
ros2 run demo_nodes_py listener     # on computer B
```

If they do not see each other:

- Check that each computer can `ping` the other.
- Discovery uses UDP multicast. Many office, school and public Wi-Fi networks block it. Try a home router or a phone hotspot, or use `ROS_STATIC_PEERS`.
- A firewall can block ROS traffic. On Ubuntu, try `sudo ufw status`.
- **Docker:** use `--network host`, as in the Linux setup command. On Docker Desktop (Windows and macOS) the container is behind its own virtual network, so talking to another computer is harder. Running two terminals in the same container always works.

## Recap

- Namespaces (`-r __ns:=/robot1`, or `namespace=` in launch files) keep robots' names apart. Write relative names in code.
- `ROS_DOMAIN_ID` (0 to 101) splits a network into separate ROS 2 worlds.
- `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keeps your nodes on your computer.
- Two computers need the same domain ID and a network that allows multicast, or static peers.

## Try it yourself

1. Change the turtlesim launch file from Lesson 2 so the whole thing runs inside a `/team_a` namespace. Hint: look up `PushROSNamespace` and `GroupAction` in `launch_ros`.
2. Spawn two copies of your robot in Gazebo with different `-name` values, as in Lesson 7.

## What next?

You have finished the tutorial. Some good next steps:

- Map a world with [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) and navigate your own robot with Nav2.
- Learn C++ nodes with the official [beginner client library tutorials](https://docs.ros.org/en/lyrical/ROS-Framework/client-libraries/Working-with-Client-Libraries.html).
- Try robot arms with [MoveIt 2](https://moveit.picknik.ai/).
- Look at the [perception projects](perception_projects.md) in this repository.
