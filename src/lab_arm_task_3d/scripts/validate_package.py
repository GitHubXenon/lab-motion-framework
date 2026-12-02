#!/usr/bin/env python3
"""Lightweight structural checks for the ROS 2 Humble package (no ROS install needed)."""
from pathlib import Path
import ast
import sys
import xml.etree.ElementTree as ET

try:
    import yaml
except ImportError:
    yaml = None

root = Path(__file__).resolve().parents[1]
errors = []

# package.xml and CMake package identity
package = ET.parse(root / "package.xml").getroot()
if package.findtext("name") != "lab_arm_task_3d":
    errors.append("package.xml name does not match lab_arm_task_3d")

# URDF kinematic chain: world z + yaw pedestal z must equal planner shoulder height.
urdf = ET.parse(root / "urdf/lab_arm_task.urdf").getroot()
joints = {j.attrib.get("name"): j for j in urdf.findall("joint")}
required = {"world_joint", "base_yaw_joint", "shoulder_joint", "elbow_joint", "ee_fixed_joint"}
if not required.issubset(joints):
    errors.append(f"URDF missing joints: {sorted(required - set(joints))}")
else:
    world_z = float(joints["world_joint"].find("origin").attrib["xyz"].split()[2])
    shoulder_mount_z = float(joints["base_yaw_joint"].find("origin").attrib["xyz"].split()[2])
    if abs(world_z + shoulder_mount_z - 0.42) > 1e-9:
        errors.append("URDF shoulder origin does not equal planner base_height 0.42 m")
    for name in ("shoulder_joint", "elbow_joint"):
        axis = joints[name].find("axis").attrib["xyz"].split()
        if axis != ["0", "1", "0"]:
            errors.append(f"{name} axis is not +Y as assumed by FK")
    elbow_x = float(joints["elbow_joint"].find("origin").attrib["xyz"].split()[0])
    ee_x = float(joints["ee_fixed_joint"].find("origin").attrib["xyz"].split()[0])
    if abs(elbow_x - 0.34) > 1e-9 or abs(ee_x - 0.26) > 1e-9:
        errors.append("URDF link translations do not match planner link lengths")

    # Visual box long dimensions must also match the joint-to-joint lengths.
    links = {link.attrib.get("name"): link for link in urdf.findall("link")}
    upper_size = links["upper_arm"].find("visual/geometry/box").attrib["size"].split()
    fore_size = links["forearm"].find("visual/geometry/box").attrib["size"].split()
    if abs(float(upper_size[0]) - 0.34) > 1e-9:
        errors.append("upper_arm visual length does not match L1=0.34 m")
    if abs(float(fore_size[0]) - 0.26) > 1e-9:
        errors.append("forearm visual length does not match L2=0.26 m")

# Python syntax of launch file.
ast.parse((root / "launch/bringup.launch.py").read_text(encoding="utf-8"))

# RViz defaults: RobotModel and MarkerArray must both be enabled and use expected topics.
rviz_path = root / "rviz/lab_arm_task.rviz"
if yaml is not None:
    config = yaml.safe_load(rviz_path.read_text(encoding="utf-8"))
    displays = config.get("Visualization Manager", {}).get("Displays", [])
    robot = next((d for d in displays if d.get("Class", "").endswith("/RobotModel")), None)
    markers = next((d for d in displays if d.get("Class", "").endswith("/MarkerArray")), None)
    if not robot or not robot.get("Enabled"):
        errors.append("RViz RobotModel display is missing or disabled")
    else:
        topic = robot.get("Description Topic", {}).get("Value")
        if robot.get("Description Source") != "Topic" or topic != "/robot_description":
            errors.append("RViz RobotModel is not configured for /robot_description")
        durability = robot.get("Description Topic", {}).get("Durability Policy")
        if durability != "Transient Local":
            errors.append("RViz RobotModel must request transient-local robot_description")
    if not markers or not markers.get("Enabled"):
        errors.append("RViz MarkerArray display is missing or disabled")
    elif markers.get("Topic", {}).get("Value") != "/scene_markers":
        errors.append("RViz MarkerArray is not configured for /scene_markers")
else:
    print("NOTE: PyYAML not installed; RViz YAML validation skipped")

launch_text = (root / "launch/bringup.launch.py").read_text(encoding="utf-8")
if "arguments=['-d', rviz_path]" not in launch_text:
    errors.append("launch file does not explicitly load the package RViz config with -d")
if "robot_state_publisher" not in launch_text or "lab_arm_task_3d_node" not in launch_text:
    errors.append("launch file is missing a required ROS node")

if errors:
    print("VALIDATION FAILED")
    for error in errors:
        print(" -", error)
    sys.exit(1)

print("PASS: package.xml, URDF axes/origins/link lengths, launch syntax, RViz RobotModel/MarkerArray settings")
