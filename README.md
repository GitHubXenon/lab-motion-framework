# Lab Motion Framework

A modular ROS 2 framework for robot motion planning, task execution, visualization, and Python orchestration.

<p align="center">
  <img src="docs/assets/overview.gif" alt="Lab Motion Framework overview" width="960">
</p>

## Overview

**Lab Motion Framework** is a reusable ROS 2 foundation for structured robot motion workflows.

It is designed around a clean separation of concerns:

- **Core motion logic** for kinematics, scene construction, and trajectory generation
- **ROS 2 runtime layer** for parameters, publishers, timers, and execution
- **Visualization layer** for RViz scene rendering and motion playback
- **Python control layer** for high-level orchestration and automation

The project is intended to serve as a practical base for future work in:

- robot motion planning,
- autonomous task sequencing,
- workspace-aware navigation,
- reusable motion primitives,
- Python-driven robot supervision,
- and modular robot software engineering.

## Key Capabilities

- Modular robot motion framework built on ROS 2 Humble
- Structured task planning and trajectory generation
- 3D robot model visualization in RViz
- Scene markers for workspaces, targets, and task states
- Python interface for high-level task control
- Clean separation between algorithmic logic and visualization logic
- Designed for extension into more advanced autonomous robot workflows

## Package Structure

The repository is organized as a ROS 2 workspace with two primary packages:

### `lab_arm_task_3d`
C++ implementation of the core motion framework.

Responsibilities include:

- robot kinematics,
- task planning,
- trajectory synthesis,
- ROS 2 integration,
- RViz visualization publishing,
- and runtime execution.

### `lab_arm_task_py`
Python interface for high-level control.

Responsibilities include:

- task triggering,
- status querying,
- repeated execution control,
- and future orchestration workflows.

## Repository Layout

```text
lab-motion-framework/
├── README.md
├── .gitignore
└── src/
    ├── lab_arm_task_3d/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── include/
    │   ├── src/
    │   ├── launch/
    │   ├── urdf/
    │   ├── rviz/
    │   ├── tests/
    │   ├── scripts/
    │   └── docs/
    └── lab_arm_task_py/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/
        └── lab_arm_task_py/
```

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- C++14 compatible compiler
- Python 3
- `colcon`
- `rosdep`

## Build

```bash
cd ~/lab-motion-framework
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Launch

```bash
ros2 launch lab_arm_task_3d bringup.launch.py
```

## Python Interface

The Python package provides a lightweight control entry point for task-level orchestration.

Example usage:

```bash
ros2 run lab_arm_task_py task_client status
ros2 run lab_arm_task_py task_client start
ros2 run lab_arm_task_py task_client stop
ros2 run lab_arm_task_py task_client replan
ros2 run lab_arm_task_py task_client repeat true
```

## Demo Media

Place the project GIF here:

```text
docs/assets/overview.gif
```

A short animation of the robot, workspace, and task execution loop helps the repository feel immediately understandable to new visitors.

## Development Notes

This repository is structured as a framework rather than a one-off demo.

The long-term goal is to reuse the same core abstractions for:

- advanced robot motion search,
- workspace planning,
- collision-aware task execution,
- multi-stage robot workflows,
- and future Python-driven agent integration.

## Checks

The repository includes local validation scripts for package structure and planner sanity checks.

Recommended before publishing changes:

```bash
bash src/lab_arm_task_3d/scripts/run_local_checks.sh
```

## License

See the package-level license files for details.

## Acknowledgments

This project was designed as a modular learning and research foundation for robot motion software.
