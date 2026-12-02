# lab_arm_task_workspace

A modular ROS 2 workspace for structured robotic task execution, RViz-based scene visualization, and Python-side task control.

This workspace is organized around a clean separation of concerns:

- `lab_arm_task_3d`: the C++ task framework, RViz visualization, URDF, and launch files.
- `lab_arm_task_py`: the Python `rclpy` control client.

The project is designed as a reusable foundation for future robotic task workflows, including motion sequencing, scene modeling, task orchestration, and higher-level automation logic.

## Demo

![Demo](https://github.com/GitHubXenon/ros2_ws/raw/main/src/lab_arm_task_3d/docs/assets/demo.gif)

The animation above shows the workspace running in RViz with the task pipeline, scene elements, and robot motion visualized end to end.

## System Overview

This workspace follows a layered design:

- **Task core**: motion planning, kinematic computation, scene construction, and trajectory generation.
- **ROS 2 integration**: publishers, parameters, launch files, and runtime orchestration.
- **Visualization layer**: RViz markers, robot model rendering, path display, and scene elements.
- **Python control layer**: lightweight `rclpy` client for status query and task control.

This structure keeps the algorithmic logic reusable while allowing visualization and control interfaces to evolve independently.

## Package Structure

### `lab_arm_task_3d`
C++ implementation of the task framework, including:

- task planning and trajectory generation,
- robot kinematics and scene setup,
- RViz visualization publishing,
- URDF-based robot description,
- ROS 2 launch integration.

### `lab_arm_task_py`
Python control client built on `rclpy`, intended for:

- task status inspection,
- higher-level task interaction,
- future Python-based orchestration and automation.

## Build

Build both packages with:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select lab_arm_task_3d lab_arm_task_py
source install/setup.bash
```

## Run

Launch the task framework with:

```bash
ros2 launch lab_arm_task_3d bringup.launch.py
```

Use the Python client with:

```bash
ros2 run lab_arm_task_py task_client status
```

## Notes

- The workspace is intended to serve as a reusable robotics foundation rather than a single-purpose demo.
- The codebase keeps the computational core, visualization layer, and Python client separated for easier extension.
- Existing inline comments are preserved to support code reading and onboarding.

## Compile

```bash
xenon@xenon-CFSV2-1:~$ cd ~/ros2_ws

find . -maxdepth 5 -name package.xml -print
./src/lab_arm_task_py/package.xml
./src/lab_arm_task_3d/package.xml
./install/lab_arm_demo_3d/share/lab_arm_demo_3d/package.xml
xenon@xenon-CFSV2-1:~/ros2_ws$ cd ~/ros2_ws

ls src/lab_arm_task_3d
ls src/lab_arm_task_py
CHECK_REPORT.md  docs     launch   package.xml  rviz     src    urdf
CMakeLists.txt   include  LICENSE  README.md    scripts  tests
lab_arm_task_py  package.xml  resource  setup.cfg  setup.py
xenon@xenon-CFSV2-1:~/ros2_ws$ cd ~/ros2_ws

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH

source /opt/ros/humble/setup.bash
xenon@xenon-CFSV2-1:~/ros2_ws$ rosdep install \
  --from-paths src/lab_arm_task_3d src/lab_arm_task_py \
  --ignore-src -r -y
ERROR: the following packages/stacks could not have their rosdep keys resolved
to system dependencies:
lab_arm_task_py: Cannot locate rosdep definition for [ament_python]
Continuing to install resolvable dependencies...
#All required rosdeps installed successfully
xenon@xenon-CFSV2-1:~/ros2_ws$ colcon list
lab_arm_task_3d	src/lab_arm_task_3d	(ros.ament_cmake)
lab_arm_task_py	src/lab_arm_task_py	(ros.ament_python)
xenon@xenon-CFSV2-1:~/ros2_ws$ cd ~/ros2_ws

colcon build --symlink-install \
  --packages-select lab_arm_task_3d lab_arm_task_py
Starting >>> lab_arm_task_3d
Finished <<< lab_arm_task_3d [8.85s]                     
Starting >>> lab_arm_task_py
Finished <<< lab_arm_task_py [0.77s]          

Summary: 2 packages finished [9.78s]
xenon@xenon-CFSV2-1:~/ros2_ws$ source install/setup.bash
xenon@xenon-CFSV2-1:~/ros2_ws$ ros2 pkg list | grep lab_arm_task
lab_arm_task_3d
lab_arm_task_py
xenon@xenon-CFSV2-1:~/ros2_ws$ ros2 launch lab_arm_task_3d bringup.launch.py
[INFO] [launch]: All log files can be found below /home/xenon/.ros/log/2026-12-02-12-26-43-936796-xenon-CFSV2-1-4645
[INFO] [launch]: Default logging verbosity is set to INFO
[INFO] [robot_state_publisher-1]: process started with pid [4646]
[INFO] [lab_arm_task_3d_node-2]: process started with pid [4648]
[INFO] [rviz2-3]: process started with pid [4650]
[lab_arm_task_3d_node-2] [INFO] [1796182004.009201510] [lab_arm_task_3d_node]: Robot: L1=0.340 m, L2=0.260 m, shoulder_origin_z=0.420 m, home=(0.000, -0.700, 1.500) rad
[lab_arm_task_3d_node-2] [INFO] [1796182004.009277906] [lab_arm_task_3d_node]: Table center=(0.380, 0.000, 0.240), size=(0.380, 0.340, 0.040) m
[lab_arm_task_3d_node-2] [INFO] [1796182004.011985812] [lab_arm_task_3d_node]: Planning OK: 36/36 stage targets, 973 joint samples.
[lab_arm_task_3d_node-2] [INFO] [1796182004.012100250] [lab_arm_task_3d_node]: Task initialized: path samples=973, stage targets=36, repeat=true, period=50.0 ms
[robot_state_publisher-1] [INFO] [1796182004.014674462] [robot_state_publisher]: got segment base_link
[robot_state_publisher-1] [INFO] [1796182004.014739543] [robot_state_publisher]: got segment ee_link
[robot_state_publisher-1] [INFO] [1796182004.014744797] [robot_state_publisher]: got segment forearm
[robot_state_publisher-1] [INFO] [1796182004.014748089] [robot_state_publisher]: got segment upper_arm
[robot_state_publisher-1] [INFO] [1796182004.014751008] [robot_state_publisher]: got segment world
[robot_state_publisher-1] [INFO] [1796182004.014754019] [robot_state_publisher]: got segment yaw_link
[rviz2-3] Warning: Ignoring XDG_SESSION_TYPE=wayland on Gnome. Use QT_QPA_PLATFORM=wayland to run on Wayland anyway.
[rviz2-3] [INFO] [1796182004.220244457] [rviz2]: Stereo is NOT SUPPORTED
[rviz2-3] [INFO] [1796182004.220378980] [rviz2]: OpenGl version: 4.6 (GLSL 4.6)
[rviz2-3] [INFO] [1796182004.235517923] [rviz2]: Stereo is NOT SUPPORTED
```

如果你愿意，我下一步可以继续给你补一版更像正式开源项目的内容：一份更强的 `README` 首页文案、一份 `docs/architecture.md`、以及一份更适合 GitHub 的项目简介和标签。
