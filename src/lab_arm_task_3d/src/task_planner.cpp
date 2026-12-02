#include "lab_arm_task_3d/task_planner.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace lab_arm_task_3d
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kEps = 1e-10;

bool nearly_equal(double a, double b, double eps = kEps)
{
  return std::fabs(a - b) <= eps;
}

}  // namespace

TaskPlanner::TaskPlanner()
: TaskPlanner(TaskParameters{})
{
}

TaskPlanner::TaskPlanner(const TaskParameters & params)
: params_(params)
{
}

const TaskParameters & TaskPlanner::params() const
{
  return params_;
}

double TaskPlanner::wrap_to_pi(double angle)
{
  while (angle > kPi) {
    angle -= kTwoPi;
  }
  while (angle < -kPi) {
    angle += kTwoPi;
  }
  return angle;
}

double TaskPlanner::clamp(double value, double lo, double hi)
{
  return std::max(lo, std::min(value, hi));
}

bool TaskPlanner::within_joint_limits(const JointConfig & q) const
{
  // 这里的限位必须与 URDF 中各 revolute joint 的 limit 保持一致。
  // base_yaw_joint: [-pi, pi]；shoulder_joint/elbow_joint: [-2.35, 2.35] rad。
  return q[0] >= -kPi && q[0] <= kPi &&
         q[1] >= -2.35 && q[1] <= 2.35 &&
         q[2] >= -2.35 && q[2] <= 2.35;
}

SceneModel TaskPlanner::build_scene() const
{
  SceneModel scene;

  // 主实验台的中心高度是 table_z，顶面高度要加上半个厚度。
  // 例如 table_z=0.24、thickness=0.04，则顶面 z=0.26 m。
  const double table_top_z = params_.table_z + params_.table_thickness * 0.5;
  scene.table_center = {params_.table_x, params_.table_y, params_.table_z};
  scene.table_size = {params_.table_length, params_.table_width, params_.table_thickness};

  // 托盘放在桌面中央略偏 -Y 的位置。
  // 它的底面与桌面顶面重合，因此托盘中心 z=table_top + thickness/2。
  scene.tray_center = {
      params_.table_x - 0.01,
      params_.table_y - 0.02,
      table_top_z + params_.tray_thickness * 0.5};
  scene.tray_size = {params_.tray_length, params_.tray_width, params_.tray_thickness};

  // 2 行 × 3 列样本位：row 沿 Y 方向增加，col 沿 X 方向增加。
  // 六个球的底部恰好落在托盘顶面：
  // well_z = 托盘顶面 + 球半径。
  const double tray_top_z = table_top_z + params_.tray_thickness;
  const double well_center_z = tray_top_z + params_.well_radius;
  const double first_well_x = params_.table_x + params_.well_origin_offset_x;
  const double first_well_y = params_.table_y + params_.well_origin_offset_y;

  scene.wells.clear();
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      const double x = first_well_x + params_.well_col_spacing * static_cast<double>(col);
      const double y = first_well_y + params_.well_row_spacing * static_cast<double>(row);
      scene.wells.push_back({x, y, well_center_z});
    }
  }
  scene.well_radius = params_.well_radius;

  // 烧杯专用支架放在主实验台的 +Y 一侧。
  // 这里先算主桌面的 +Y 边缘，再加间隙和支架半宽，确保两个长方体不相交。
  const double table_positive_y_edge = params_.table_y + params_.table_width * 0.5;
  const double stand_center_y = table_positive_y_edge + params_.beaker_side_gap +
                                params_.beaker_stand_width * 0.5;
  scene.beaker_stand_center = {params_.table_x, stand_center_y, params_.table_z};
  scene.beaker_stand_size = {params_.beaker_stand_length,
                             params_.beaker_stand_width,
                             params_.beaker_stand_thickness};

  // 烧杯圆柱的底面放在支架顶面，中心高度=支架顶面+烧杯高度/2。
  const double stand_top_z = params_.table_z + params_.beaker_stand_thickness * 0.5;
  scene.beaker_center = {params_.table_x, stand_center_y,
                         stand_top_z + params_.beaker_height * 0.5};
  scene.beaker_radius = params_.beaker_radius;
  scene.beaker_height = params_.beaker_height;

  return scene;
}

Vec3 TaskPlanner::forward_kinematics(const JointConfig & q) const
{
  // q[0]：底座 yaw，绕 Z 轴旋转；q[1]、q[2]：肩/肘关节，绕 Y 轴旋转。
  const double yaw = q[0];
  const double shoulder = q[1];
  const double elbow = q[2];

  // 先在机械臂所在的竖直平面里计算“水平伸展半径”。
  // 第二节连杆相对 world X 方向的夹角是 shoulder + elbow。
  const double radial =
      params_.link1_length * std::cos(shoulder) +
      params_.link2_length * std::cos(shoulder + elbow);

  Vec3 result;
  // 底座 yaw 把平面内的 radial 投影到 world X/Y。
  result.x = radial * std::cos(yaw);
  result.y = radial * std::sin(yaw);

  // 重要：这里必须与 URDF 的 joint axis xyz="0 1 0" 一致。
  // 右手定则下，绕 +Y 轴正向旋转会把局部 +X 转向 world -Z（向下）。
  // 因此 Z 高度使用减号，而不是加号。这正是 v13 中导致上下镜像的错误。
  result.z = params_.base_height -
             params_.link1_length * std::sin(shoulder) -
             params_.link2_length * std::sin(shoulder + elbow);
  return result;
}

bool TaskPlanner::inverse_kinematics_2link(const Vec3 & target,
                                           double base_yaw,
                                           double elbow_sign,
                                           JointConfig * out) const
{
  if (out == nullptr) {
    return false;
  }

  // 目标点到 base 轴线的水平距离（XY 平面半径）。
  const double radial = std::sqrt(target.x * target.x + target.y * target.y);

  // 由于 FK 中 Z = base_height - L1*sin(q1) - L2*sin(q1+q2)，
  // 所以反解时使用 dz = base_height - target.z，不能写成 target.z-base_height。
  const double dz = params_.base_height - target.z;

  const double l1 = params_.link1_length;
  const double l2 = params_.link2_length;
  const double distance_squared = radial * radial + dz * dz;
  const double raw_cos_elbow =
      (distance_squared - l1 * l1 - l2 * l2) / (2.0 * l1 * l2);

  // 余弦值只能在 [-1, 1]。超出较多代表目标点在机械臂可达范围之外。
  if (raw_cos_elbow < -1.000001 || raw_cos_elbow > 1.000001) {
    return false;
  }

  const double cos_elbow = clamp(raw_cos_elbow, -1.0, 1.0);
  const double sin_elbow = elbow_sign * std::sqrt(std::max(0.0, 1.0 - cos_elbow * cos_elbow));

  const double elbow = std::atan2(sin_elbow, cos_elbow);
  const double shoulder = std::atan2(dz, radial) -
      std::atan2(l2 * sin_elbow, l1 + l2 * cos_elbow);

  (*out)[0] = wrap_to_pi(base_yaw);
  (*out)[1] = wrap_to_pi(shoulder);
  (*out)[2] = wrap_to_pi(elbow);
  return within_joint_limits(*out);
}

bool TaskPlanner::inverse_kinematics(const Vec3 & target,
                                     const JointConfig & seed,
                                     JointConfig * out) const
{
  if (out == nullptr) {
    return false;
  }

  // 底座绕 Z 轴转向目标点。之后剩余问题就变成一个竖直平面内的二连杆 IK。
  const double base_yaw = std::atan2(target.y, target.x);

  JointConfig elbow_up{};
  JointConfig elbow_down{};
  const bool up_ok = inverse_kinematics_2link(target, base_yaw, +1.0, &elbow_up);
  const bool down_ok = inverse_kinematics_2link(target, base_yaw, -1.0, &elbow_down);

  if (!up_ok && !down_ok) {
    return false;
  }
  if (up_ok && !down_ok) {
    *out = elbow_up;
    return true;
  }
  if (!up_ok && down_ok) {
    *out = elbow_down;
    return true;
  }

  // 两种肘部构型都可达时，选择与当前 seed 关节角差异较小的一组。
  // 这样可以减少相邻任务阶段突然切换到另一种肘部姿态的情况。
  const auto distance_to_seed = [&](const JointConfig & candidate) {
    double total = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
      const double difference = wrap_to_pi(candidate[i] - seed[i]);
      total += difference * difference;
    }
    return total;
  };

  *out = distance_to_seed(elbow_up) <= distance_to_seed(elbow_down)
             ? elbow_up : elbow_down;
  return true;
}

double TaskPlanner::shortest_angle_lerp(double a, double b, double t) const
{
  // 角度不能简单使用 b-a：例如从 +179° 到 -179°，直接插值会转近一整圈。
  // wrap_to_pi 将差值折叠到 [-pi, pi]，因此总沿较短方向插值。
  const double difference = wrap_to_pi(b - a);
  return wrap_to_pi(a + difference * t);
}

void TaskPlanner::append_segment(const JointConfig & from,
                                 const JointConfig & to,
                                 int samples,
                                 std::vector<JointConfig> * joint_path,
                                 std::vector<Vec3> * ee_path) const
{
  if (joint_path == nullptr || ee_path == nullptr) {
    return;
  }
  if (samples < 2) {
    samples = 2;
  }

  // 这里做的是关节空间插值：每一帧先插值三个关节角，再用 FK 计算末端位置。
  // 所以 joint_path 和 ee_path 的第 i 个元素永远描述同一帧，不允许分开生成。
  for (int i = 0; i < samples; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(samples - 1);
    JointConfig q{};
    for (std::size_t joint = 0; joint < 3; ++joint) {
      q[joint] = shortest_angle_lerp(from[joint], to[joint], t);
    }

    // 每段的第一个点通常与上一段最后一点重复；跳过重复点，避免播放时停顿。
    const bool duplicate = !joint_path->empty() &&
        nearly_equal(joint_path->back()[0], q[0]) &&
        nearly_equal(joint_path->back()[1], q[1]) &&
        nearly_equal(joint_path->back()[2], q[2]);

    if (!duplicate) {
      joint_path->push_back(q);
      ee_path->push_back(forward_kinematics(q));
    }
  }
}

TaskPlan TaskPlanner::build_plan() const
{
  TaskPlan plan;
  plan.scene = build_scene();

  // 起点先放入轨迹。此后每加入一个 waypoint，都会追加一段插值动画。
  JointConfig previous_q = params_.home_q;
  plan.joint_path.push_back(previous_q);
  plan.ee_path.push_back(forward_kinematics(previous_q));

  // 这个小函数把“一个三维目标点”变成“一个可执行关节姿态 + 一段动画”。
  // 如果 IK 失败，立即停止整个计划，不再偷偷跳过目标点生成残缺轨迹。
  auto add_waypoint = [&](const Vec3 & target, const std::string & label) -> bool {
    JointConfig target_q{};
    if (!inverse_kinematics(target, previous_q, &target_q)) {
      std::ostringstream message;
      message << "IK failed at '" << label << "' target ("
              << target.x << ", " << target.y << ", " << target.z << ") m";
      plan.status = message.str();
      return false;
    }

    append_segment(previous_q, target_q, params_.samples_per_segment,
                   &plan.joint_path, &plan.ee_path);
    previous_q = target_q;

    plan.stage_targets.push_back(target);
    plan.stage_target_path_indices.push_back(plan.ee_path.size() - 1);
    plan.stage_labels.push_back(label);
    return true;
  };

  const auto offset_z = [](const Vec3 & point, double offset) {
    Vec3 result = point;
    result.z += offset;
    return result;
  };

  if (plan.scene.wells.size() != 6) {
    plan.status = "Scene error: the sample tray must contain exactly six positions.";
    plan.joint_path.clear();
    plan.ee_path.clear();
    return plan;
  }

  // 严格按 2×3 网格顺序执行：第 1 行左到右，再第 2 行左到右。
  // 每个样本位的三个阶段：接近 → 操作高度 → 撤离。
  // 随后在托盘外侧的烧杯支架处执行：接近 → 操作高度 → 撤离。
  for (std::size_t index = 0; index < plan.scene.wells.size(); ++index) {
    const Vec3 & well = plan.scene.wells[index];
    const std::string prefix = "Sample " + std::to_string(index + 1);

    if (!add_waypoint(offset_z(well, params_.well_approach_height), prefix + " / approach")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }
    if (!add_waypoint(offset_z(well, params_.well_operation_height), prefix + " / operation")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }
    if (!add_waypoint(offset_z(well, params_.well_retreat_height), prefix + " / retreat")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }

    const Vec3 & beaker = plan.scene.beaker_center;
    if (!add_waypoint(offset_z(beaker, params_.beaker_approach_height), prefix + " / beaker approach")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }
    if (!add_waypoint(offset_z(beaker, params_.beaker_operation_height), prefix + " / beaker operation")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }
    if (!add_waypoint(offset_z(beaker, params_.beaker_retreat_height), prefix + " / beaker retreat")) {
      plan.joint_path.clear();
      plan.ee_path.clear();
      return plan;
    }
  }

  plan.success = (plan.stage_targets.size() == 36 && plan.joint_path.size() > 1);
  if (plan.success) {
    plan.status = "Full task plan: 6 sample positions x (sample + beaker stages), 36 waypoints.";
  } else {
    plan.status = "Plan incomplete: expected 36 stage targets.";
  }
  return plan;
}

}  // namespace lab_arm_task_3d
