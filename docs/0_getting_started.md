# Setup

You need a computer with ROS 2 **Lyrical Luth** and Gazebo. There are two ways to get it:

- **Docker (recommended).** Works on Linux, Windows and macOS. Everything the lessons need is already installed, and the example code is already built.
- **Install on Ubuntu 26.04.** Best if you already run Ubuntu 26.04 and want ROS 2 directly on your machine.

Pick one and follow it to the end of this page.

## Option 1: Docker

### Step 1: Install Docker

Follow Docker's official guide for your system:

- **Linux:** [Docker Engine](https://docs.docker.com/engine/install/). Then let your user run Docker without `sudo`, using [these steps](https://docs.docker.com/engine/install/linux-postinstall/).
- **Windows 10/11:** [Docker Desktop with WSL 2](https://docs.docker.com/desktop/features/wsl/). Install Ubuntu from the Microsoft Store and run every command below inside the Ubuntu (WSL) terminal.
- **macOS:** [Docker Desktop for Mac](https://docs.docker.com/desktop/setup/install/mac-install/), and [XQuartz](https://www.xquartz.org/) so that windows like RViz can open. Log out and back in after installing XQuartz.

Check that Docker works:

```bash
docker run --rm hello-world
```

You should see `Hello from Docker!`.

### Step 2: Build the tutorial image

Get the tutorial code and build the image. This downloads about 4 GB and takes 10 to 30 minutes the first time.

```bash
git clone https://github.com/AmbarishGK/ROS2-Tutorial.git
cd ROS2-Tutorial
docker build -f docker/Dockerfile -t ros2-tutorial .
```

The image has ROS 2 Lyrical desktop tools, Gazebo Jetty, Nav2, and the lesson examples already built in `~/ros2_ws`.

### Step 3: Start the container

The command depends on your system, because each one shows windows (RViz, Gazebo, turtlesim) in a different way.

=== "Linux"

    ```bash
    xhost +local:docker
    docker run -it --name ros2-tutorial \
      --network host \
      -e DISPLAY=$DISPLAY \
      -v /tmp/.X11-unix:/tmp/.X11-unix \
      --device /dev/dri \
      ros2-tutorial
    ```

    `xhost +local:docker` lets the container open windows on your screen. Run it again after each reboot.

    If your computer has no `/dev/dri` (some virtual machines), remove the `--device /dev/dri` line.

=== "Windows (WSL 2)"

    Run this in the Ubuntu (WSL) terminal. Windows 11 and recent Windows 10 builds show Linux windows through WSLg.

    ```bash
    docker run -it --name ros2-tutorial \
      -e DISPLAY=$DISPLAY \
      -e WAYLAND_DISPLAY=$WAYLAND_DISPLAY \
      -e XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR \
      -e PULSE_SERVER=$PULSE_SERVER \
      -v /tmp/.X11-unix:/tmp/.X11-unix \
      -v /mnt/wslg:/mnt/wslg \
      ros2-tutorial
    ```

=== "macOS"

    One time only: open XQuartz, go to **Settings > Security**, and tick **Allow connections from network clients**. Then run this in the macOS Terminal so RViz can draw 3D through XQuartz, and restart XQuartz:

    ```bash
    defaults write org.xquartz.X11 enable_iglx -bool true
    ```

    Each time you start the container:

    ```bash
    xhost + 127.0.0.1
    docker run -it --name ros2-tutorial \
      -e DISPLAY=host.docker.internal:0 \
      -e LIBGL_ALWAYS_INDIRECT=1 \
      ros2-tutorial
    ```

    3D apps through XQuartz are slow, and the Gazebo window may not open at all. The Gazebo lessons show how to run Gazebo without its window and watch the robot in RViz instead.

You are now inside the container. The prompt looks like `ros@...:~$`.

!!! note "Your work is kept"
    The container is not deleted when you exit. To get back into it later, run:

    ```bash
    docker start -ai ros2-tutorial
    ```

    To start fresh, delete it with `docker rm ros2-tutorial` and run the `docker run` command again.

### Open more terminals

Most lessons need two or three terminals at once. Open a new terminal window on your computer and run:

```bash
docker exec -it ros2-tutorial bash
```

Every terminal inside the container already has ROS 2 and the examples ready to use. You do not need to `source` anything.

## Option 2: Install on Ubuntu 26.04

ROS 2 Lyrical binary packages are built for Ubuntu 26.04 (Resolute). These steps follow the [official install guide](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html).

**1. Add the ROS 2 package source.**

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

**2. Install ROS 2 and the packages the lessons use.**

```bash
sudo apt update && sudo apt upgrade
sudo apt install ros-dev-tools ros-lyrical-desktop ros-lyrical-ros-gz \
  ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
  ros-lyrical-nav2-minimal-tb3-sim ros-lyrical-nav2-minimal-tb4-sim \
  ros-lyrical-joint-state-publisher-gui ros-lyrical-xacro \
  ros-lyrical-rqt-tf-tree \
  ros-lyrical-teleop-twist-keyboard ros-lyrical-rosbag2-storage-mcap
```

**3. Load ROS 2 in every new terminal.** This adds a line to your `~/.bashrc`:

```bash
echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**4. Build the lesson examples.**

```bash
git clone https://github.com/AmbarishGK/ROS2-Tutorial.git ~/ROS2-Tutorial
mkdir -p ~/ros2_ws/src
cp -r ~/ROS2-Tutorial/examples/* ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --symlink-install
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## Check that everything works

Run these inside the container (or on your Ubuntu machine).

```bash
echo $ROS_DISTRO
ros2 doctor
```

The first line should print `lyrical`. `ros2 doctor` checks your setup and should end with a line like `All 3 checks passed`.

Now check that windows can open:

```bash
ros2 run turtlesim turtlesim_node
```

A blue window with a turtle should appear. Press ++ctrl+c++ in the terminal to close it.

If no window appears, see [Windows do not open](troubleshooting.md#windows-do-not-open).

## Using a different ROS 2 version

The lessons are written and tested for Lyrical. Most commands also work on **Jazzy** (Ubuntu 24.04, supported until May 2029). The main difference you will notice: on Jazzy, turtlesim messages are in the `turtlesim` package (`turtlesim/srv/Spawn`), and on Lyrical they moved to `turtlesim_msgs` (`turtlesim_msgs/srv/Spawn`).

To build the Docker image for Jazzy instead:

```bash
docker build -f docker/Dockerfile --build-arg ROS_DISTRO=jazzy -t ros2-tutorial:jazzy .
```

!!! warning
    Only Lyrical is tested automatically. The Jazzy build uses the same package names, but it is not run by the weekly test.

**Next:** [Lesson 1: Nodes, topics, services and actions](1_nodes_topics_services.md)
