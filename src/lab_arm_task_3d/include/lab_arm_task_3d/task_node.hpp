#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "lab_arm_task_3d/common_types.hpp"
#include "lab_arm_task_3d/task_planner.hpp"
#include "lab_arm_task_3d/visualization_publisher.hpp"

namespace lab_arm_task_3d
{

// LabArmTaskNode 是 ROS 2 适配层：
// TaskPlanner 负责计算；VisualizationPublisher 负责画 Marker；本类负责把两边接到 ROS。
// 同时它还提供一组标准 ROS 2 service，方便 Python 或其他节点把它当成一个可调用的任务引擎。
class LabArmTaskNode : public rclcpp::Node
{
public:
  explicit LabArmTaskNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void declare_and_load_parameters();
  void build_or_fallback_plan();
  void publish_tick();
  void publish_status_message();

  void handle_start_task(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handle_stop_task(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handle_replan_task(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handle_get_status(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void handle_set_repeat(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  // /joint_states 告诉 robot_state_publisher 当前三个关节角是多少。
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;

  // 任务状态字符串单独发出来，便于 Python 脚本、日志或外部监控读取。
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  // 定时器每 50 ms 调用 publish_tick()，让轨迹持续播放。
  rclcpp::TimerBase::SharedPtr timer_;

  // 对外 service：开始、停止、重新规划、查询状态、切换循环播放。
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr status_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr repeat_srv_;

  TaskParameters params_;
  TaskPlanner planner_;
  std::unique_ptr<VisualizationPublisher> viz_;

  TaskPlan plan_;
  std::size_t path_index_{0};
  bool initialized_{false};
  bool running_{true};
  std::string status_text_;
};

}  // namespace lab_arm_task_3d
