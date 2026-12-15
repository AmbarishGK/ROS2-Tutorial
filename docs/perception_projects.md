# Perception projects

These pages describe bigger projects that run object detection with ROS 2: **YOLO** for 2D detection in camera images, and **MMDetection3D** for 3D detection in LiDAR point clouds, on a PC with an NVIDIA GPU or on an NVIDIA Jetson.

!!! warning "Written for ROS 2 Humble, not re-tested"
    These projects were built for ROS 2 Humble on Ubuntu 22.04, with their own Docker images, and were **not** updated or tested with the rest of this tutorial. They need an NVIDIA GPU. Expect to adjust versions if you use them with a newer ROS 2. The core lessons 1 to 13 do not depend on them.

| Page | What it covers |
|------|----------------|
| [YOLO](yolo_example.md) | 2D object detection with YOLO in a ROS 2 node |
| [MMDetection3D](README_mmdetection3d.md) | 3D LiDAR detection with MMDetection3D |
| [ROS 2 and MMDetection3D](README_ros2_mmdetect_container.md) | Running MMDetection3D with ROS 2 in a container |
| [Vision suite](vision_suite_readme.md) | YOLO and MMDetection3D together in one GPU container |
| [Vision suite usage guide](vision_suite_guide.md) | How to run the combined vision suite image |
| [Jetson Orin Nano and MMDetection3D](jetson_mmdet3d_suite.md) | MMDetection3D on a Jetson Orin Nano |
| [Jetson vision suite](ROS2_Jetson_Vision_Suite_README.md) | The full vision suite on Jetson |

The code for these projects is in the `image_demo/`, `mmdetect_lidar_demo/` and `ros2demo/` folders and the `docker/Dockerfile.*` files of the repository.
