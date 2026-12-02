#pragma once

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "lab_arm_task_3d/common_types.hpp"

namespace lab_arm_task_3d
{

// VisualizationPublisher 只负责把已经计算好的几何数据变成 RViz Marker。
// 它不计算 IK、不选择任务顺序，也不修改机械臂关节角。
class VisualizationPublisher
{
public:
  explicit VisualizationPublisher(rclcpp::Node * node);

  void publish(const TaskPlan & plan,
               const JointConfig & current_q,
               const Vec3 & ee_pose,
               std::size_t path_index,
               const std::string & status);

private:
  visualization_msgs::msg::Marker make_cube(
      int id, const std::string & name_space,
      const Vec3 & center, const Vec3 & size,
      const std_msgs::msg::ColorRGBA & color) const;

  visualization_msgs::msg::Marker make_sphere(
      int id, const std::string & name_space,
      const Vec3 & center, double radius,
      const std_msgs::msg::ColorRGBA & color) const;

  visualization_msgs::msg::Marker make_cylinder(
      int id, const std::string & name_space,
      const Vec3 & center, double radius, double height,
      const std_msgs::msg::ColorRGBA & color) const;

  visualization_msgs::msg::Marker make_line_strip(
      int id, const std::string & name_space,
      const std::vector<Vec3> & points,
      const std_msgs::msg::ColorRGBA & color,
      double width) const;

  static std_msgs::msg::ColorRGBA rgba(double r, double g, double b, double a);

  rclcpp::Node * node_{nullptr};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace lab_arm_task_3d
