#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace lab_arm_task_3d
{

// -----------------------------------------------------------------------------
// Vec3：一个最简单的三维坐标。
// -----------------------------------------------------------------------------
// 这里没有使用 Eigen，是为了让初学者先看懂最基本的数据结构。
// x、y、z 的单位统一为米（m），并且全部使用 world 坐标系。
// 本工程约定：X 向实验台前方，Y 向实验台右侧，Z 竖直向上。
struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

// 三个关节的角度，单位全部为弧度（rad）。
// q[0] = 底座绕 Z 轴旋转的 yaw。
// q[1] = 肩关节绕局部/世界 Y 轴旋转的角度。
// q[2] = 肘关节绕 Y 轴旋转的角度。
// 注意：本 URDF 中 +Y 轴的正向旋转会让连杆的 +X 方向朝 -Z（向下）转。
using JointConfig = std::array<double, 3>;

// -----------------------------------------------------------------------------
// TaskParameters：整套仿真场景和规划器的可调参数。
// -----------------------------------------------------------------------------
// 把这些量集中在一个结构体中，避免参数散落在多个 cpp 文件里。
// 后面 ROS 节点会把它们注册成 ROS 参数，因此无需修改 C++ 就能调场景。
struct TaskParameters
{
  // ----- 机械臂几何 -----
  double link1_length{0.34};       // 第一节连杆长度，单位 m。
  double link2_length{0.26};       // 第二节连杆长度，单位 m。
  double base_height{0.42};       // 肩关节旋转中心世界高度；工作台面 z=0.26，底座立柱高 0.16 m。

  // ----- 主实验台 -----
  // table_z 是桌面实体长方体的中心高度，不是桌面上表面高度。
  double table_x{0.38};
  double table_y{0.00};
  double table_z{0.24};
  double table_length{0.38};      // 沿 world X 的长度。
  double table_width{0.34};       // 沿 world Y 的宽度。
  double table_thickness{0.04};

  // ----- 放在主实验台上的 2×3 网格托盘 -----
  double tray_length{0.30};
  double tray_width{0.18};
  double tray_thickness{0.018};
  double well_row_spacing{0.08};  // 两行之间的 Y 间距。
  double well_col_spacing{0.08};  // 三列之间的 X 间距。
  double well_radius{0.016};      // 试皿/样本球半径；这里只是可视化占位物。
  double well_origin_offset_x{-0.09}; // 第一列相对桌面中心的 X 偏移。
  double well_origin_offset_y{-0.06}; // 第一行相对桌面中心的 Y 偏移。

  // ----- 烧杯侧边支架 -----
  // 烧杯不放在主实验台上，而是放到 +Y 一侧的独立小支架上。
  // side_gap 是主实验台边缘与支架边缘之间的空隙。
  double beaker_side_gap{0.005};
  double beaker_stand_length{0.16};
  double beaker_stand_width{0.14};
  double beaker_stand_thickness{0.04};
  double beaker_radius{0.040};
  double beaker_height{0.12};

  // ----- 任务路径的高度偏移 -----
  // 这些高度是相对于对应的样本球中心/烧杯几何中心而言的。
  double well_approach_height{0.12};
  double well_operation_height{0.04};
  double well_retreat_height{0.16};
  double beaker_approach_height{0.16};
  double beaker_operation_height{0.09};
  double beaker_retreat_height{0.20};

  // ----- 起始关节姿态 -----
  // 这组角度按 URDF 的真实 +Y 关节轴定义选择，FK 计算出的末端在桌面上方。
  JointConfig home_q{{0.00, -0.70, 1.50}};

  bool repeat_trajectory{true};
  double publish_period_ms{50.0};
  int samples_per_segment{28};
};

// -----------------------------------------------------------------------------
// SceneModel：把“画面中的场景”作为一个整体保存。
// -----------------------------------------------------------------------------
// 规划器和可视化器共享同一份 SceneModel：规划器不能偷偷使用一套坐标，
// RViz 又使用另一套坐标。所有中心点和尺寸都以 world 坐标系、米为单位。
struct SceneModel
{
  Vec3 table_center;
  Vec3 table_size;

  Vec3 tray_center;
  Vec3 tray_size;

  std::vector<Vec3> wells;         // 固定为 6 个，按 row-major：第一行 3 个，再第二行 3 个。
  double well_radius{0.016};

  Vec3 beaker_stand_center;
  Vec3 beaker_stand_size;

  Vec3 beaker_center;              // 圆柱 Marker 的几何中心。
  double beaker_radius{0.040};
  double beaker_height{0.12};
};

// -----------------------------------------------------------------------------
// TaskPlan：一次完整演示所需的规划结果。
// -----------------------------------------------------------------------------
struct TaskPlan
{
  SceneModel scene;

  // joint_path[i] 是第 i 帧的三个关节角。
  std::vector<JointConfig> joint_path;

  // ee_path[i] 是同一帧由 FK 算出的末端位置；与 joint_path 一一对应。
  std::vector<Vec3> ee_path;

  // stage_targets 保存 36 个任务阶段目标：每个样本 3 段、烧杯 3 段。
  // stage_target_path_indices 保存每个目标点在 joint_path/ee_path 中的终点索引。
  std::vector<Vec3> stage_targets;
  std::vector<std::size_t> stage_target_path_indices;
  std::vector<std::string> stage_labels;

  bool success{false};
  std::string status;
};

}  // namespace lab_arm_task_3d
