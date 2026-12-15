# ROS 2 Tutorial

A hands-on ROS 2 tutorial for beginners. Start with a simulated turtle and finish with a robot that navigates on its own.

**Read it here: <https://ambarishgk.github.io/ROS2-Tutorial/>**

[![Test the tutorial](https://github.com/AmbarishGK/ROS2-Tutorial/actions/workflows/test.yml/badge.svg)](https://github.com/AmbarishGK/ROS2-Tutorial/actions/workflows/test.yml)

- Written for **ROS 2 Lyrical Luth** (long-term support until May 2031) and **Gazebo Jetty**.
- Runs on Linux, Windows (WSL 2) and macOS with one Docker image, on Intel/AMD and ARM.
- 13 lessons: nodes, topics, services, actions, parameters, launch files, packages, TF2, RViz, URDF, Gazebo, Nav2, rosbag2, debugging tools, custom interfaces, lifecycle nodes and multi-robot setups.
- Every lesson's commands are tested automatically on every change and every week.

## Quick start

```bash
git clone https://github.com/AmbarishGK/ROS2-Tutorial.git
cd ROS2-Tutorial
docker build -f docker/Dockerfile -t ros2-tutorial .
```

Then follow [Setup](https://ambarishgk.github.io/ROS2-Tutorial/0_getting_started/) to start the container with graphics on your system.

## What is in this repository

| Folder | Contents |
|--------|----------|
| `docs/` | The tutorial pages (MkDocs) |
| `examples/` | ROS 2 packages used in the lessons: `my_first_pkg`, `my_interfaces`, `interfaces_demo`, `my_robot` |
| `docker/Dockerfile` | The tutorial image: ROS 2 Lyrical, Gazebo, Nav2, and the examples built in `~/ros2_ws` |
| `scripts/smoke_test.sh` | Runs every lesson's commands without a screen and checks the results |
| `.github/workflows/` | Automatic tests, and publishing the site to GitHub Pages |
| `image_demo/`, `mmdetect_lidar_demo/`, `ros2demo/`, `docker/Dockerfile.*` | Perception projects (YOLO, MMDetection3D) written for ROS 2 Humble, not re-tested |

## Run the tests yourself

```bash
docker run --rm ros2-tutorial bash /home/ros/scripts/smoke_test.sh            # lessons 1 to 8 and 10 to 13
docker run --rm ros2-tutorial bash /home/ros/scripts/smoke_test.sh nav2-only  # lesson 9
```

## Preview the site

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
mkdocs serve
```

Open <http://127.0.0.1:8000/>. The site is published to GitHub Pages by `.github/workflows/mkdocs.yml` when changes reach `main`.

## Credits

Written by [Ambarish G K](https://github.com/AmbarishGK). It began as course material for CMPE 249 Intelligent Autonomous Systems at San José State University (Fall 2025, instructor Dr. Kaikai Liu). See [About](https://ambarishgk.github.io/ROS2-Tutorial/about/).

## License

[MIT](LICENSE)
