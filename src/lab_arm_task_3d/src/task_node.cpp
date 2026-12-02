#include "lab_arm_task_3d/task_node.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace lab_arm_task_3d
{

LabArmTaskNode::LabArmTaskNode(const rclcpp::NodeOptions & options)
: Node("lab_arm_task_3d_node", options),
  planner_(TaskParameters{})
{
  // 第一步：先从 ROS 参数系统读取所有场景和运动学参数。
  declare_and_load_parameters();

  // 第二步：创建 /joint_states 发布器。robot_state_publisher 订阅它，
  // 根据 URDF 和三个关节角更新每个 Link 的 TF。
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10));

  // 第三步：创建任务状态发布器，Python 节点可以直接订阅它。
  status_pub_ = create_publisher<std_msgs::msg::String>(
      "/lab_arm_task/status", rclcpp::QoS(10));

  // 第四步：创建可视化发布器。它独立发布 /scene_markers，完全不参与运动学计算。
  viz_ = std::make_unique<VisualizationPublisher>(this);

  // 第五步：对外 service。这样 Python 或其他节点就能调用这个任务引擎。
  start_srv_ = create_service<std_srvs::srv::Trigger>(
      "/lab_arm_task/start_task",
      std::bind(&LabArmTaskNode::handle_start_task, this, std::placeholders::_1, std::placeholders::_2));
  stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/lab_arm_task/stop_task",
      std::bind(&LabArmTaskNode::handle_stop_task, this, std::placeholders::_1, std::placeholders::_2));
  replan_srv_ = create_service<std_srvs::srv::Trigger>(
      "/lab_arm_task/replan_task",
      std::bind(&LabArmTaskNode::handle_replan_task, this, std::placeholders::_1, std::placeholders::_2));
  status_srv_ = create_service<std_srvs::srv::Trigger>(
      "/lab_arm_task/get_status",
      std::bind(&LabArmTaskNode::handle_get_status, this, std::placeholders::_1, std::placeholders::_2));
  repeat_srv_ = create_service<std_srvs::srv::SetBool>(
      "/lab_arm_task/set_repeat",
      std::bind(&LabArmTaskNode::handle_set_repeat, this, std::placeholders::_1, std::placeholders::_2));

  // 第六步：启动时先完整规划一轮六个样本位的任务。
  build_or_fallback_plan();

  // 第七步：不要等第一个 timer 周期，立刻发布一次关节角和场景 Marker。
  // 这样即便 RViz 比节点晚打开，Marker 也会在下一个 50 ms 周期重新发布。
  publish_tick();

  // 第八步：创建周期定时器，持续推进路径索引，实现动画。
  const auto period = std::chrono::duration<double, std::milli>(params_.publish_period_ms);
  timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&LabArmTaskNode::publish_tick, this));

  RCLCPP_INFO(get_logger(),
              "Task initialized: path samples=%zu, stage targets=%zu, repeat=%s, period=%.1f ms",
              plan_.joint_path.size(), plan_.stage_targets.size(),
              params_.repeat_trajectory ? "true" : "false", params_.publish_period_ms);
}

void LabArmTaskNode::declare_and_load_parameters()
{
  // 先建立一套完整默认值，再允许 launch 文件覆盖其中任何一项。
  params_ = TaskParameters{};

  // 机械臂的连杆长度和肩关节高度不在这里声明成可覆盖的 ROS 参数。
  // 原因：这些尺寸同时写在 URDF 的关节原点/Visual 几何中；如果只覆盖规划器参数，
  // FK/IK 会按新尺寸计算，而 robot_state_publisher 仍按旧 URDF 显示，二者必然错位。
  // 这个工程把几何尺寸视为整体一致的“机器人本体”，因此需要同步修改 C++ 与 URDF。

  // 主实验台的位置和大小。
  params_.table_x = declare_parameter<double>("table_x", params_.table_x);
  params_.table_y = declare_parameter<double>("table_y", params_.table_y);
  params_.table_z = declare_parameter<double>("table_z", params_.table_z);
  params_.table_length = declare_parameter<double>("table_length", params_.table_length);
  params_.table_width = declare_parameter<double>("table_width", params_.table_width);
  params_.table_thickness = declare_parameter<double>("table_thickness", params_.table_thickness);

  // 托盘和 2×3 样本位的尺寸/间距。
  params_.tray_length = declare_parameter<double>("tray_length", params_.tray_length);
  params_.tray_width = declare_parameter<double>("tray_width", params_.tray_width);
  params_.tray_thickness = declare_parameter<double>("tray_thickness", params_.tray_thickness);
  params_.well_row_spacing = declare_parameter<double>("well_row_spacing", params_.well_row_spacing);
  params_.well_col_spacing = declare_parameter<double>("well_col_spacing", params_.well_col_spacing);
  params_.well_radius = declare_parameter<double>("well_radius", params_.well_radius);
  params_.well_origin_offset_x = declare_parameter<double>("well_origin_offset_x", params_.well_origin_offset_x);
  params_.well_origin_offset_y = declare_parameter<double>("well_origin_offset_y", params_.well_origin_offset_y);

  // 烧杯支架在桌面 +Y 一侧，位置由桌宽、支架宽度和 side_gap 自动计算。
  params_.beaker_side_gap = declare_parameter<double>("beaker_side_gap", params_.beaker_side_gap);
  params_.beaker_stand_length = declare_parameter<double>("beaker_stand_length", params_.beaker_stand_length);
  params_.beaker_stand_width = declare_parameter<double>("beaker_stand_width", params_.beaker_stand_width);
  params_.beaker_stand_thickness = declare_parameter<double>("beaker_stand_thickness", params_.beaker_stand_thickness);
  params_.beaker_radius = declare_parameter<double>("beaker_radius", params_.beaker_radius);
  params_.beaker_height = declare_parameter<double>("beaker_height", params_.beaker_height);

  // 六个样本位和烧杯各自的接近/操作/撤离高度。
  params_.well_approach_height = declare_parameter<double>("well_approach_height", params_.well_approach_height);
  params_.well_operation_height = declare_parameter<double>("well_operation_height", params_.well_operation_height);
  params_.well_retreat_height = declare_parameter<double>("well_retreat_height", params_.well_retreat_height);
  params_.beaker_approach_height = declare_parameter<double>("beaker_approach_height", params_.beaker_approach_height);
  params_.beaker_operation_height = declare_parameter<double>("beaker_operation_height", params_.beaker_operation_height);
  params_.beaker_retreat_height = declare_parameter<double>("beaker_retreat_height", params_.beaker_retreat_height);

  // 三个关节的起始角；单位是弧度，不是度数。
  params_.home_q[0] = declare_parameter<double>("home_q0", params_.home_q[0]);
  params_.home_q[1] = declare_parameter<double>("home_q1", params_.home_q[1]);
  params_.home_q[2] = declare_parameter<double>("home_q2", params_.home_q[2]);

  params_.repeat_trajectory = declare_parameter<bool>("repeat_trajectory", params_.repeat_trajectory);
  params_.publish_period_ms = declare_parameter<double>("publish_period_ms", params_.publish_period_ms);
  params_.samples_per_segment = declare_parameter<int>("samples_per_segment", params_.samples_per_segment);

  // 参数全部读取后再创建真正使用这套参数的规划器。
  planner_ = TaskPlanner(params_);

  RCLCPP_INFO(get_logger(),
              "Robot: L1=%.3f m, L2=%.3f m, shoulder_origin_z=%.3f m, home=(%.3f, %.3f, %.3f) rad",
              params_.link1_length, params_.link2_length, params_.base_height,
              params_.home_q[0], params_.home_q[1], params_.home_q[2]);
  RCLCPP_INFO(get_logger(),
              "Table center=(%.3f, %.3f, %.3f), size=(%.3f, %.3f, %.3f) m",
              params_.table_x, params_.table_y, params_.table_z,
              params_.table_length, params_.table_width, params_.table_thickness);
}

void LabArmTaskNode::build_or_fallback_plan()
{
  plan_ = planner_.build_plan();
  status_text_ = plan_.status;

  if (!plan_.success || plan_.joint_path.size() < 2) {
    // 不把失败伪装成“部分成功”。如果 IK 有任一目标不可达，日志会明确显示目标名称。
    RCLCPP_ERROR(get_logger(), "Full task plan was NOT generated: %s", plan_.status.c_str());
    plan_.joint_path.clear();
    plan_.ee_path.clear();
    plan_.stage_targets.clear();
    plan_.stage_target_path_indices.clear();
    plan_.stage_labels.clear();

    // 仍发布一个安全的初始姿态，保证 RViz 中可以检查机器人和场景。
    // 注意：这不是动画，也不代表任务成功。
    plan_.joint_path.push_back(params_.home_q);
    plan_.ee_path.push_back(planner_.forward_kinematics(params_.home_q));
    status_text_ = "PLANNING FAILED - static home pose only";
    running_ = false;
  } else {
    RCLCPP_INFO(get_logger(), "Planning OK: %zu/36 stage targets, %zu joint samples.",
                plan_.stage_targets.size(), plan_.joint_path.size());
    running_ = true;
  }

  path_index_ = 0;
  initialized_ = true;
}

void LabArmTaskNode::publish_status_message()
{
  std_msgs::msg::String msg;
  msg.data = status_text_ +
             " | index=" + std::to_string(path_index_) +
             " / samples=" + std::to_string(plan_.joint_path.size()) +
             (running_ ? " | running" : " | stopped");
  status_pub_->publish(msg);
}

void LabArmTaskNode::publish_tick()
{
  if (!initialized_ || plan_.joint_path.empty()) {
    return;
  }

  if (path_index_ >= plan_.joint_path.size()) {
    if (params_.repeat_trajectory && plan_.joint_path.size() > 1) {
      path_index_ = 0;
    } else {
      path_index_ = plan_.joint_path.size() - 1;
      running_ = false;
    }
  }

  const JointConfig & q = plan_.joint_path[path_index_];

  // JointState 的 name 和 position 按相同顺序一一对应。
  sensor_msgs::msg::JointState joint_message;
  joint_message.header.stamp = now();
  joint_message.name = {"base_yaw_joint", "shoulder_joint", "elbow_joint"};
  joint_message.position = {q[0], q[1], q[2]};
  joint_pub_->publish(joint_message);

  // 末端 Marker 不使用另一个独立轨迹；它直接由当前要发布的关节角 FK 计算。
  // 因此绿色球与 URDF 的 ee_link 使用同一组关节角和同一套坐标约定。
  const Vec3 current_ee = planner_.forward_kinematics(q);
  const std::string current_status = status_text_ +
      (params_.repeat_trajectory ? " (looping)" : "");
  viz_->publish(plan_, q, current_ee, path_index_, current_status);

  publish_status_message();

  if (running_ && (plan_.joint_path.size() > 1 || !params_.repeat_trajectory)) {
    ++path_index_;
  }
}

void LabArmTaskNode::handle_start_task(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (plan_.joint_path.empty()) {
    response->success = false;
    response->message = "Task plan is empty.";
    return;
  }
  running_ = true;
  path_index_ = 0;
  response->success = true;
  response->message = "Task started. " + status_text_;
}

void LabArmTaskNode::handle_stop_task(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  running_ = false;
  response->success = true;
  response->message = "Task stopped.";
}

void LabArmTaskNode::handle_replan_task(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  build_or_fallback_plan();
  path_index_ = 0;
  response->success = !plan_.joint_path.empty();
  response->message = status_text_;
}

void LabArmTaskNode::handle_get_status(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  response->success = true;
  response->message = status_text_ +
      " | index=" + std::to_string(path_index_) +
      " | samples=" + std::to_string(plan_.joint_path.size()) +
      (running_ ? " | running" : " | stopped");
}

void LabArmTaskNode::handle_set_repeat(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  params_.repeat_trajectory = request->data;
  planner_ = TaskPlanner(params_);
  response->success = true;
  response->message = std::string("repeat_trajectory set to ") + (request->data ? "true" : "false");
}

}  // namespace lab_arm_task_3d
