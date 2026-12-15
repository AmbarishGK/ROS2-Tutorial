# 2. Parameters and launch files

Nodes have settings called **parameters** that you can read and change while they run. **Launch files** start many nodes at once, with their parameters, from one command.

!!! info "Before you start"
    Finish [Lesson 1](1_nodes_topics_services.md). You need **2 terminals**.

## Step 1: Look at parameters

**Terminal 1:**

```bash
ros2 run turtlesim turtlesim_node
```

**Terminal 2:**

```bash
ros2 param list /turtlesim
```

```text title="Expected output (shortened)"
  background_b
  background_g
  background_r
  holonomic
  ...
  use_sim_time
```

Read one value, and ask what it means and which values are allowed:

```bash
ros2 param get /turtlesim background_r
ros2 param describe /turtlesim background_r
```

`describe` tells you `background_r` is an integer from 0 to 255.

## Step 2: Change a parameter while the node runs

```bash
ros2 param set /turtlesim background_r 150
```

```text title="Expected output"
Set parameter successful
```

The window turns purple.

## Step 3: Save and load parameters

Save all of the node's current parameters to a YAML file:

```bash
ros2 param dump /turtlesim > turtlesim_params.yaml
cat turtlesim_params.yaml
```

Stop turtlesim in Terminal 1 (++ctrl+c++) and start it again with the saved file:

```bash
ros2 run turtlesim turtlesim_node --ros-args --params-file turtlesim_params.yaml
```

The purple background is back. You can also set one parameter when starting a node:

```bash
ros2 run turtlesim turtlesim_node --ros-args -p background_g:=200
```

Stop turtlesim before the next step.

## Step 4: A launch file

Starting each node in its own terminal gets tiring fast. A launch file is a Python file that lists the nodes to start. Here is the one we will run, from the example package `my_first_pkg`:

```python title="examples/my_first_pkg/launch/turtlesim_mimic.launch.py"
--8<-- "examples/my_first_pkg/launch/turtlesim_mimic.launch.py"
```

It starts three nodes:

- Two turtlesim windows. `namespace` puts each one's topics under a prefix, so they do not clash: `/turtlesim1/turtle1/pose` and `/turtlesim2/turtle1/pose`.
- `mimic`, which reads one turtle's pose and sends matching velocity commands to the other. `remappings` connect its generic topic names to the real ones.

The first window gets its colors from this YAML file:

```yaml title="examples/my_first_pkg/config/turtlesim.yaml"
--8<-- "examples/my_first_pkg/config/turtlesim.yaml"
```

**Terminal 1:**

```bash
ros2 launch my_first_pkg turtlesim_mimic.launch.py
```

Two windows open: a blue one and a dark one.

**Terminal 2:** make the first turtle drive in a circle:

```bash
ros2 topic pub --rate 1 /turtlesim1/turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: -1.8}}"
```

The turtle in the second window copies the first one. Stop both terminals with ++ctrl+c++.

!!! tip "Where are the example files?"
    The source is in the repository under `examples/`. In the Docker image it is built in `~/ros2_ws`. `ros2 pkg prefix --share my_first_pkg` prints where the installed launch and config files are.

## Recap

- `ros2 param list / get / set / describe` work on a running node.
- `ros2 param dump` saves parameters, `--params-file` loads them, `-p name:=value` sets one at start.
- A launch file starts many nodes with namespaces, parameters and remappings.
- `ros2 launch <package> <file>` runs a launch file that a package installed.

## Try it yourself

1. Change `background_b` in `~/ros2_ws/src/my_first_pkg/config/turtlesim.yaml`, rebuild with `cd ~/ros2_ws && colcon build`, and launch again.
2. Launch files can take arguments. Run `ros2 launch my_first_pkg tf_demo.launch.py --show-args` to see an example. You will use that file in Lesson 5.

**Next:** [Lesson 3: Your first package](3_create_package_pubsub.md)
