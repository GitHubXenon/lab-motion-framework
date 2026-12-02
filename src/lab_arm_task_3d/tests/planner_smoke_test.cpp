// This test is deliberately ROS-free: TaskPlanner contains only standard C++.
// It checks the default task plan and geometric invariants before the ROS layer is launched.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "lab_arm_task_3d/task_planner.hpp"

namespace
{
constexpr double kTolerance = 1e-8;

double distance_2d(const lab_arm_task_3d::Vec3 & a,
                   const lab_arm_task_3d::Vec3 & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

double wrap_to_pi(double value)
{
  constexpr double kPi = 3.14159265358979323846;
  while (value > kPi) value -= 2.0 * kPi;
  while (value < -kPi) value += 2.0 * kPi;
  return value;
}
}  // namespace

int main()
{
  using namespace lab_arm_task_3d;

  const TaskParameters params{};
  const TaskPlanner planner(params);
  const SceneModel scene = planner.build_scene();
  const TaskPlan plan = planner.build_plan();

  // 1. Task completeness: 2 rows x 3 columns and six stages per sample cycle.
  assert(scene.wells.size() == 6);
  assert(plan.success);
  assert(plan.stage_targets.size() == 36);
  assert(plan.stage_target_path_indices.size() == 36);
  assert(plan.stage_labels.size() == 36);
  assert(plan.joint_path.size() > 1);
  assert(plan.joint_path.size() == plan.ee_path.size());

  // 2. The planner's forward kinematics and the saved EE trajectory must agree
  //    frame-by-frame. This guards against displaying a path from different joints.
  double min_ee_z = std::numeric_limits<double>::infinity();
  double max_ee_z = -std::numeric_limits<double>::infinity();
  double min_elbow_z = std::numeric_limits<double>::infinity();
  double max_joint_step = 0.0;
  for (std::size_t i = 0; i < plan.joint_path.size(); ++i) {
    const JointConfig & q = plan.joint_path[i];
    const Vec3 fk = planner.forward_kinematics(q);
    const Vec3 & saved = plan.ee_path[i];
    assert(std::fabs(fk.x - saved.x) < kTolerance);
    assert(std::fabs(fk.y - saved.y) < kTolerance);
    assert(std::fabs(fk.z - saved.z) < kTolerance);

    min_ee_z = std::min(min_ee_z, fk.z);
    max_ee_z = std::max(max_ee_z, fk.z);
    const double elbow_z = params.base_height -
        params.link1_length * std::sin(q[1]);
    min_elbow_z = std::min(min_elbow_z, elbow_z);

    assert(q[0] >= -3.14159265358979323846 - kTolerance);
    assert(q[0] <=  3.14159265358979323846 + kTolerance);
    assert(q[1] >= -2.35 - kTolerance && q[1] <= 2.35 + kTolerance);
    assert(q[2] >= -2.35 - kTolerance && q[2] <= 2.35 + kTolerance);

    if (i > 0) {
      for (std::size_t j = 0; j < 3; ++j) {
        max_joint_step = std::max(
            max_joint_step,
            std::fabs(wrap_to_pi(q[j] - plan.joint_path[i - 1][j])));
      }
    }
  }

  // 3. Every saved stage target must exactly match the trajectory endpoint
  //    recorded for it (not a guessed index such as path_index / 6).
  for (std::size_t i = 0; i < plan.stage_targets.size(); ++i) {
    const std::size_t path_index = plan.stage_target_path_indices[i];
    assert(path_index < plan.ee_path.size());
    const Vec3 & a = plan.stage_targets[i];
    const Vec3 & b = plan.ee_path[path_index];
    assert(std::fabs(a.x - b.x) < kTolerance);
    assert(std::fabs(a.y - b.y) < kTolerance);
    assert(std::fabs(a.z - b.z) < kTolerance);
  }

  // 4. Desktop/tray/well heights and bounds.
  const double table_top = params.table_z + params.table_thickness * 0.5;
  const double tray_bottom = scene.tray_center.z - scene.tray_size.z * 0.5;
  const double tray_top = scene.tray_center.z + scene.tray_size.z * 0.5;
  assert(std::fabs(tray_bottom - table_top) < kTolerance);
  assert(tray_top > table_top);
  for (const Vec3 & well : scene.wells) {
    assert(well.x - scene.well_radius >= scene.tray_center.x - scene.tray_size.x * 0.5 - kTolerance);
    assert(well.x + scene.well_radius <= scene.tray_center.x + scene.tray_size.x * 0.5 + kTolerance);
    assert(well.y - scene.well_radius >= scene.tray_center.y - scene.tray_size.y * 0.5 - kTolerance);
    assert(well.y + scene.well_radius <= scene.tray_center.y + scene.tray_size.y * 0.5 + kTolerance);
    assert(std::fabs(well.z - (tray_top + scene.well_radius)) < kTolerance);
  }

  // 5. The side stand sits outside the +Y table edge with the configured gap.
  const double table_positive_y = params.table_y + params.table_width * 0.5;
  const double stand_near_y = scene.beaker_stand_center.y - scene.beaker_stand_size.y * 0.5;
  assert(std::fabs((stand_near_y - table_positive_y) - params.beaker_side_gap) < kTolerance);

  // The beaker cylinder must fit entirely on its stand and rest on its top face.
  assert(std::fabs(scene.beaker_center.z - scene.beaker_height * 0.5 -
                   (scene.beaker_stand_center.z + scene.beaker_stand_size.z * 0.5)) < kTolerance);
  assert(std::fabs(scene.beaker_center.x - scene.beaker_stand_center.x) + scene.beaker_radius <=
         scene.beaker_stand_size.x * 0.5 + kTolerance);
  assert(std::fabs(scene.beaker_center.y - scene.beaker_stand_center.y) + scene.beaker_radius <=
         scene.beaker_stand_size.y * 0.5 + kTolerance);
  for (const Vec3 & well : scene.wells) {
    assert(distance_2d(well, scene.beaker_center) > scene.well_radius + scene.beaker_radius);
  }

  // 6. The full animated chain remains above the tabletop at its endpoint
  //    samples, and the home shoulder height matches the URDF origin sum.
  assert(min_ee_z > table_top);
  assert(min_elbow_z > table_top);
  assert(std::fabs(params.base_height - (0.26 + 0.16)) < kTolerance);

  std::cout << "PASS: wells=" << scene.wells.size()
            << ", stage_targets=" << plan.stage_targets.size()
            << ", joint_samples=" << plan.joint_path.size()
            << ", ee_samples=" << plan.ee_path.size() << '\n';
  std::cout << "PASS: EE z range=" << min_ee_z << ".." << max_ee_z
            << " m, minimum elbow z=" << min_elbow_z << " m\n";
  std::cout << "PASS: side gap=" << params.beaker_side_gap
            << " m, max per-frame joint step=" << max_joint_step << " rad\n";
  std::cout << "PLAN: " << plan.status << '\n';
  return 0;
}
