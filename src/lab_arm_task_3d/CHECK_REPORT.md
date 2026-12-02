# Validation Report

This package is organized as a reusable ROS 2 task framework.

Key checks:

- `package.xml` package name is `lab_arm_task_3d`
- URDF joint axes and link lengths match the planner geometry
- Launch file loads the package RViz config through `-d`
- RViz config enables `RobotModel`, `MarkerArray`, `TF`, and `Grid`
- Python service client package is installed separately as `lab_arm_task_py`

Use `scripts/validate_package.py` for lightweight non-ROS checks.
