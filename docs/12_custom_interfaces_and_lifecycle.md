# 12. Custom interfaces and lifecycle nodes

Two things you need once your project grows: your own **message and service types**, and **lifecycle nodes** that start up in clear, controlled steps.

!!! info "Before you start"
    Finish [Lesson 11](11_rqt_rviz_tf_debugging.md). You need **2 terminals**.

## Part 1: Your own message and service

Use the standard types (`std_msgs`, `geometry_msgs`, `sensor_msgs` and so on) when one fits. When none does, define your own.

### The interface package

Interfaces live in their own package, built with CMake. The example is `my_interfaces`:

```text
my_interfaces/
├── msg/Num.msg
├── srv/AddThreeInts.srv
├── CMakeLists.txt
└── package.xml
```

```text title="msg/Num.msg"
--8<-- "examples/my_interfaces/msg/Num.msg"
```

```text title="srv/AddThreeInts.srv"
--8<-- "examples/my_interfaces/srv/AddThreeInts.srv"
```

Each line is a type and a name. Lines starting with `#` are comments. Field types include `bool`, `int32`, `int64`, `float64`, `string`, arrays like `float64[]`, and other messages like `geometry_msgs/Point`.

`CMakeLists.txt` turns these files into Python and C++ code:

```cmake title="CMakeLists.txt (the important part)"
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Num.msg"
  "srv/AddThreeInts.srv"
)

ament_export_dependencies(rosidl_default_runtime)
```

And `package.xml` needs these lines:

```xml title="package.xml (the important part)"
<buildtool_depend>rosidl_default_generators</buildtool_depend>
<exec_depend>rosidl_default_runtime</exec_depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

!!! tip "Create one yourself"
    `ros2 pkg create my_msgs --build-type ament_cmake --license MIT` makes the package. Add a `msg` folder and the lines above, then build. Interface packages must use `ament_cmake`, even if all your nodes are Python.

### Use it

The package `interfaces_demo` has a Python node that publishes `Num` messages. It only needs to import the type:

```python title="examples/interfaces_demo/interfaces_demo/num_publisher.py"
--8<-- "examples/interfaces_demo/interfaces_demo/num_publisher.py"
```

and list `my_interfaces` as a dependency in its `package.xml`: `<depend>my_interfaces</depend>`.

**Terminal 1:**

```bash
ros2 interface show my_interfaces/msg/Num
ros2 run interfaces_demo num_publisher
```

**Terminal 2:**

```bash
ros2 topic echo /num
```

```text title="Expected output"
num: 3
---
num: 4
---
```

Now the service. Stop the publisher, then in **Terminal 1**:

```bash
ros2 run interfaces_demo add_three_ints_server
```

**Terminal 2:**

```bash
ros2 service call /add_three_ints my_interfaces/srv/AddThreeInts "{a: 1, b: 2, c: 3}"
```

The response ends with `sum=6`.

!!! warning "Build order"
    When you change a `.msg` or `.srv` file, rebuild the interface package and then the packages that use it. `colcon build` from the workspace folder handles the order for you, because of the `<depend>` line.

## Part 2: Lifecycle nodes

A normal node starts working as soon as it starts. A **lifecycle node** (also called a managed node) moves through states, and something outside tells it when to move:

```text
 unconfigured --configure--> inactive --activate--> active
      ^                         |  ^                  |
      +--------cleanup----------+  +----deactivate----+
```

- **unconfigured**: just started. Nothing set up.
- **inactive**: configured (parameters read, connections made) but not working yet.
- **active**: working.
- From any state, `shutdown` ends it.

This makes a system start in a known order. Nav2 from [Lesson 9](9_navigation_nav2.md) works this way: its lifecycle manager configures and activates the map server first, then localization, then the planners.

### Try it

**Terminal 1:**

```bash
ros2 run lifecycle lifecycle_talker
```

It says it is unconfigured, and publishes nothing yet.

**Terminal 2:**

```bash
ros2 lifecycle nodes
ros2 lifecycle get /lc_talker
```

```text title="Expected output"
/lc_talker
unconfigured [1]
```

See which transitions are allowed now:

```bash
ros2 lifecycle list /lc_talker
```

Configure it, then activate it:

```bash
ros2 lifecycle set /lc_talker configure
ros2 lifecycle set /lc_talker activate
```

Each prints `Transitioning successful`. Terminal 1 now prints `Lifecycle publisher is active. Publishing: [Lifecycle HelloWorld #...]`, and you can see the messages:

```bash
ros2 topic echo /lifecycle_chatter
```

Deactivate it, and publishing stops while the node keeps running:

```bash
ros2 lifecycle set /lc_talker deactivate
```

To write your own lifecycle node, see the [lifecycle demo source](https://github.com/ros2/demos/tree/lyrical/lifecycle) and, for Python, [`lifecycle_py`](https://github.com/ros2/demos/tree/lyrical/lifecycle_py).

## Recap

- Custom types go in `.msg` and `.srv` files in an `ament_cmake` package with `rosidl_generate_interfaces`.
- Other packages `<depend>` on it and import the types like any other.
- Lifecycle nodes move through unconfigured, inactive and active. `ros2 lifecycle get / list / set` control them.

## Try it yourself

1. Add a `string label` field to `Num.msg`, rebuild, and update `num_publisher` to fill it in.
2. Take the lifecycle talker all the way to `shutdown`. What does `ros2 lifecycle get` say afterwards?

**Next:** [Lesson 13: Many robots and networking](13_multi_robot_and_networking.md)
