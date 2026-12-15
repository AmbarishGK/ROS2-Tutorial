# About

This tutorial was written by **Ambarish G K** ([GitHub](https://github.com/AmbarishGK), [LinkedIn](https://www.linkedin.com/in/ambarishgk/)).

## History

It started in Fall 2025 as course material for **CMPE 249 Intelligent Autonomous Systems** at San José State University, with [Dr. Kaikai Liu](https://www.sjsu.edu/cmpe/faculty/tenure-line/kaikai-liu.php) as course instructor, who guided the course framework, robotics lab setup and simulation-based learning environment. It was written for ROS 2 Humble and Gazebo Classic.

In December 2026 it was rewritten for everyone, not just one class:

- Moved to **ROS 2 Lyrical Luth** and the current **Gazebo** (Jetty). Gazebo Classic is no longer available.
- Every lesson now has complete, working example code in [`examples/`](https://github.com/AmbarishGK/ROS2-Tutorial/tree/main/examples).
- An automatic test builds the Docker image and runs every lesson's commands, on every change and every week.
- New setup, cheat sheet and troubleshooting pages.

## Contributing

Found a mistake, or a step that does not work for you? [Open an issue](https://github.com/AmbarishGK/ROS2-Tutorial/issues) or a pull request. Each page has an edit button at the top right.

To preview the site on your computer:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
mkdocs serve
```

Then open <http://127.0.0.1:8000/>.

## License

The tutorial and example code are under the [MIT License](https://github.com/AmbarishGK/ROS2-Tutorial/blob/main/LICENSE).
