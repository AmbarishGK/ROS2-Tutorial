# 3. Your first package

Time to write code. You will create a ROS 2 **package**, add a Python node that publishes messages, build it with **colcon**, and run it. Then you will run a matching subscriber.

!!! info "Before you start"
    Finish [Lesson 2](2_parameters_and_launchfiles.md). You need **2 terminals**.

## The words you need

- A **package** is a folder of code with a `package.xml` file that lists its name and what it depends on. It is the unit you build, install and share.
- A **workspace** is a folder that holds packages. Ours is `~/ros2_ws`, with packages in `~/ros2_ws/src`.
- **colcon** is the build tool. It builds every package in `src` and puts the results in `install`.

## Step 1: Create a package

```bash
cd ~/ros2_ws/src
ros2 pkg create my_talker --build-type ament_python --dependencies rclpy std_msgs --license MIT
```

`ament_python` means a pure Python package. The command makes this layout:

```text
my_talker/
├── my_talker/          <- your Python code goes here
│   └── __init__.py
├── package.xml         <- name, version, dependencies
├── resource/my_talker
├── setup.cfg
├── setup.py            <- tells colcon which programs to install
└── test/               <- style checks that run with "colcon test"
```

!!! tip
    Put the package name right after `create`. `--dependencies` takes a list, so a name written after it would be read as one more dependency.

## Step 2: Write the publisher

Create the file `~/ros2_ws/src/my_talker/my_talker/talker.py`:

```bash
nano ~/ros2_ws/src/my_talker/my_talker/talker.py
```

Paste this code, then save with ++ctrl+o++ ++enter++ and exit with ++ctrl+x++.

```python title="talker.py"
--8<-- "examples/my_first_pkg/my_first_pkg/publisher.py"
```

What it does:

- `create_publisher(String, 'chatter', 10)` makes a publisher for `String` messages on the topic `chatter`. The `10` is the queue size: how many messages to keep if the network is slow.
- `create_timer(0.5, self.on_timer)` calls `on_timer` every half second, and that publishes one message.
- `get_logger().info(...)` prints a line to the terminal, with a time stamp.
- `with rclpy.init(args=args):` starts ROS 2 and shuts it down cleanly when the block ends. Catching `KeyboardInterrupt` means ++ctrl+c++ exits without a long error.

## Step 3: Register the program

Open `~/ros2_ws/src/my_talker/setup.py` and find `entry_points`. Add one line so it looks like this:

```python
    entry_points={
        'console_scripts': [
            'talker = my_talker.talker:main',
        ],
    },
```

This says: install a program called `talker` that runs the `main` function in `my_talker/talker.py`.

## Step 4: Build and run

```bash
cd ~/ros2_ws
colcon build --packages-select my_talker
source install/setup.bash
```

!!! warning "Always run colcon from the workspace folder"
    Run `colcon build` in `~/ros2_ws`, not inside `src` or a package folder. Otherwise it makes `build` and `install` folders in the wrong place.

`source install/setup.bash` tells this terminal about the new package. Do it after every build that adds a package or a program, in every terminal where you want to use it.

**Terminal 1:**

```bash
ros2 run my_talker talker
```

```text title="Expected output"
[INFO] [...] [talker]: Publishing: "Hello ROS 2: 0"
[INFO] [...] [talker]: Publishing: "Hello ROS 2: 1"
```

## Step 5: The subscriber

The subscriber is already written for you in the example package `my_first_pkg`:

```python title="examples/my_first_pkg/my_first_pkg/subscriber.py"
--8<-- "examples/my_first_pkg/my_first_pkg/subscriber.py"
```

`create_subscription` uses the same message type and topic name as the publisher. ROS 2 calls `on_message` each time a message arrives.

**Terminal 2:**

```bash
ros2 run my_first_pkg listener
```

```text title="Expected output"
[INFO] [...] [listener]: I heard: "Hello ROS 2: 7"
[INFO] [...] [listener]: I heard: "Hello ROS 2: 8"
```

Your talker and the example listener are in different packages, but they talk because they use the same topic and type.

## Step 6: Check the code style

Each new package comes with tests that check the code style. Run them:

```bash
cd ~/ros2_ws
colcon test --packages-select my_talker
colcon test-result --verbose
```

!!! note
    The `xmllint` test downloads a schema from the internet. If you are offline, that one test fails. The others still tell you about your code.

## Recap

- `ros2 pkg create` makes a package. Put the name first.
- Python programs are listed under `entry_points` in `setup.py`.
- Build with `colcon build` from the workspace folder, then `source install/setup.bash`.
- A publisher and a subscriber only need to agree on the topic name and message type.

## Try it yourself

1. Add a parameter to the talker for the message text. Hint: `self.declare_parameter('text', 'Hello ROS 2')` and `self.get_parameter('text').value`. Then run it with `--ros-args -p text:=Hi`.
2. Write your own listener in `my_talker` that prints only every fifth message.

**Next:** [Lesson 4: Writing services](4_services_and_actions.md)
