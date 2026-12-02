#pragma once

#include <string>
#include <vector>

#include "lab_arm_task_3d/common_types.hpp"

namespace lab_arm_task_3d
{

// TaskPlanner 是“纯机器人学/任务规划”类。
// 它不创建 ROS 节点、不发布 Topic，也不直接操作 RViz。
// 这样设计的好处是：即使以后把 RViz 换成别的可视化工具，运动学和任务规划仍可复用。
class TaskPlanner
{
public:
  TaskPlanner();
  explicit TaskPlanner(const TaskParameters & params);

  const TaskParameters & params() const;

  // 根据同一份参数生成桌面、2×3 托盘、六个样本球和侧边烧杯支架的几何模型。
  SceneModel build_scene() const;

  // 生成一整轮任务：六个样本位，每个位点都走“接近、操作、撤离”，
  // 然后在侧边烧杯位置走“接近、操作、撤离”。总共 6 × 6 = 36 个阶段目标。
  TaskPlan build_plan() const;

  // 正运动学 FK：输入三个关节角，输出末端在 world 坐标系中的 xyz（米）。
  Vec3 forward_kinematics(const JointConfig & q) const;

private:
  static double wrap_to_pi(double angle);
  static double clamp(double value, double lo, double hi);
  bool within_joint_limits(const JointConfig & q) const;

  // 逆运动学 IK：尝试求出到达 target 的关节角；seed 用来选择离当前姿态较近的解。
  bool inverse_kinematics(const Vec3 & target,
                          const JointConfig & seed,
                          JointConfig * out) const;
  bool inverse_kinematics_2link(const Vec3 & target,
                                double base_yaw,
                                double elbow_sign,
                                JointConfig * out) const;

  // 在两个关节姿态之间做角度最短路插值，并且逐点用 FK 计算末端位置。
  void append_segment(const JointConfig & from,
                      const JointConfig & to,
                      int samples,
                      std::vector<JointConfig> * joint_path,
                      std::vector<Vec3> * ee_path) const;
  double shortest_angle_lerp(double a, double b, double t) const;

  TaskParameters params_;
};

}  // namespace lab_arm_task_3d
