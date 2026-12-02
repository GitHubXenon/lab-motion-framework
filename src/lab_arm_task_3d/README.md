# lab_arm_task_3d

A formal ROS 2 Humble package for a 3-DOF arm task framework with a 2×3 virtual sample tray and a side-mounted beaker stand.

The project is split into two layers:

- `lab_arm_task_3d` — C++ ROS 2 package for planning, visualization, and task execution.
- `lab_arm_task_py` — Python `rclpy` package for service-based control.

## What the framework provides

- A reusable C++ task planner (`TaskPlanner`) that builds a scene model and a full 36-stage task path.
- A dedicated RViz publisher (`VisualizationPublisher`) that turns the scene and trajectory into `MarkerArray` messages.
- A ROS 2 node (`LabArmTaskNode`) that publishes `/joint_states`, scene markers, and standard services for Python clients.
- A Python CLI client that can start, stop, replan, query status, and toggle repeating playback.

## Build

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select lab_arm_task_3d lab_arm_task_py
source install/setup.bash
```

## Run

```bash
ros2 launch lab_arm_task_3d bringup.launch.py
```

## Python control

```bash
ros2 run lab_arm_task_py task_client status
ros2 run lab_arm_task_py task_client start
ros2 run lab_arm_task_py task_client stop
ros2 run lab_arm_task_py task_client replan
ros2 run lab_arm_task_py task_client repeat true
```

## ROS interfaces

- `/joint_states` — current joint angles for `robot_state_publisher`
- `/scene_markers` — RViz scene markers
- `/lab_arm_task/status` — status text topic for monitoring
- `/lab_arm_task/start_task` — `std_srvs/Trigger`
- `/lab_arm_task/stop_task` — `std_srvs/Trigger`
- `/lab_arm_task/replan_task` — `std_srvs/Trigger`
- `/lab_arm_task/get_status` — `std_srvs/Trigger`
- `/lab_arm_task/set_repeat` — `std_srvs/SetBool`

## Notes

The geometry in `common_types.hpp` and `urdf/lab_arm_task.urdf` must stay synchronized with the planner's kinematics.
If the physical dimensions change, update both files together and run the validation script.
