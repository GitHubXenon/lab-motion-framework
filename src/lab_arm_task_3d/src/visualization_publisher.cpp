#include "lab_arm_task_3d/visualization_publisher.hpp"

#include <algorithm>
#include <utility>

#include "geometry_msgs/msg/point.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace lab_arm_task_3d
{
namespace
{
geometry_msgs::msg::Point to_point(const Vec3 & p)
{
  geometry_msgs::msg::Point point;
  point.x = p.x;
  point.y = p.y;
  point.z = p.z;
  return point;
}
}  // namespace

VisualizationPublisher::VisualizationPublisher(rclcpp::Node * node)
: node_(node)
{
  // RViz 的 MarkerArray Display 会订阅这个 Topic。
  // SystemDefaultsQoS 与下面每 50 ms 重新发布一次的方式配合使用。
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/scene_markers", rclcpp::QoS(10));
}

std_msgs::msg::ColorRGBA VisualizationPublisher::rgba(double r, double g, double b, double a)
{
  std_msgs::msg::ColorRGBA color;
  color.r = static_cast<float>(r);
  color.g = static_cast<float>(g);
  color.b = static_cast<float>(b);
  color.a = static_cast<float>(a);
  return color;
}

visualization_msgs::msg::Marker VisualizationPublisher::make_cube(
    int id, const std::string & name_space,
    const Vec3 & center, const Vec3 & size,
    const std_msgs::msg::ColorRGBA & color) const
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = node_->now();
  marker.ns = name_space;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::CUBE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = center.x;
  marker.pose.position.y = center.y;
  marker.pose.position.z = center.z;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = size.x;
  marker.scale.y = size.y;
  marker.scale.z = size.z;
  marker.color = color;
  return marker;
}

visualization_msgs::msg::Marker VisualizationPublisher::make_sphere(
    int id, const std::string & name_space,
    const Vec3 & center, double radius,
    const std_msgs::msg::ColorRGBA & color) const
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = node_->now();
  marker.ns = name_space;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = center.x;
  marker.pose.position.y = center.y;
  marker.pose.position.z = center.z;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = radius * 2.0;
  marker.scale.y = radius * 2.0;
  marker.scale.z = radius * 2.0;
  marker.color = color;
  return marker;
}

visualization_msgs::msg::Marker VisualizationPublisher::make_cylinder(
    int id, const std::string & name_space,
    const Vec3 & center, double radius, double height,
    const std_msgs::msg::ColorRGBA & color) const
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = node_->now();
  marker.ns = name_space;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::CYLINDER;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = center.x;
  marker.pose.position.y = center.y;
  marker.pose.position.z = center.z;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = radius * 2.0;
  marker.scale.y = radius * 2.0;
  marker.scale.z = height;
  marker.color = color;
  return marker;
}

visualization_msgs::msg::Marker VisualizationPublisher::make_line_strip(
    int id, const std::string & name_space,
    const std::vector<Vec3> & points,
    const std_msgs::msg::ColorRGBA & color,
    double width) const
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = "world";
  marker.header.stamp = node_->now();
  marker.ns = name_space;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = width;
  marker.color = color;
  for (const Vec3 & point : points) {
    marker.points.push_back(to_point(point));
  }
  return marker;
}

void VisualizationPublisher::publish(const TaskPlan & plan,
                                     const JointConfig & current_q,
                                     const Vec3 & ee_pose,
                                     std::size_t path_index,
                                     const std::string & status)
{
  (void)current_q;  // 当前视觉显示直接使用 FK 得到的末端位置；关节数组由 JointState 显示。

  visualization_msgs::msg::MarkerArray array;

  // 主实验台：棕色大长方体。
  array.markers.push_back(make_cube(
      0, "scene_table", plan.scene.table_center, plan.scene.table_size,
      rgba(0.62, 0.48, 0.32, 1.0)));

  // 2×3 样本托盘：颜色比主桌面更深，让六个球有清楚的承载面。
  array.markers.push_back(make_cube(
      1, "scene_tray", plan.scene.tray_center, plan.scene.tray_size,
      rgba(0.20, 0.24, 0.29, 1.0)));

  // 托盘上的六个球只是仿真占位标记，不代表真实试剂或真实液体。
  for (std::size_t i = 0; i < plan.scene.wells.size(); ++i) {
    array.markers.push_back(make_sphere(
        100 + static_cast<int>(i), "scene_wells", plan.scene.wells[i],
        plan.scene.well_radius, rgba(0.15, 0.68, 0.92, 1.0)));
  }

  // 烧杯支架单独放在主实验台 +Y 侧，不覆盖任何一个样本球。
  array.markers.push_back(make_cube(
      2, "beaker_stand", plan.scene.beaker_stand_center,
      plan.scene.beaker_stand_size, rgba(0.34, 0.37, 0.42, 1.0)));

  // 半透明圆柱代表仿真烧杯。圆柱底面与支架顶面重合。
  array.markers.push_back(make_cylinder(
      200, "scene_beaker", plan.scene.beaker_center,
      plan.scene.beaker_radius, plan.scene.beaker_height,
      rgba(0.25, 0.78, 0.88, 0.55)));

  // 已走过的末端轨迹。ee_path 与 joint_path 由同一次 FK 生成，一一对应。
  if (plan.ee_path.size() > 1) {
    const std::size_t safe_index = std::min(path_index, plan.ee_path.size() - 1);
    std::vector<Vec3> travelled(plan.ee_path.begin(), plan.ee_path.begin() + safe_index + 1);
    array.markers.push_back(make_line_strip(
        300, "ee_path", travelled, rgba(1.0, 0.78, 0.16, 1.0), 0.009));
  }

  // 橙色目标球显示当前轨迹段的终点；绿色球显示实时 FK 末端。
  // 这两个球分别代表“接下来要去哪里”和“当前末端在哪里”。
  std::string displayed_status = status;
  if (!plan.stage_targets.empty() && !plan.stage_target_path_indices.empty()) {
    auto it = std::lower_bound(plan.stage_target_path_indices.begin(),
                               plan.stage_target_path_indices.end(), path_index);
    std::size_t stage_index = 0;
    if (it == plan.stage_target_path_indices.end()) {
      stage_index = plan.stage_targets.size() - 1;
    } else {
      stage_index = static_cast<std::size_t>(
          std::distance(plan.stage_target_path_indices.begin(), it));
    }
    array.markers.push_back(make_sphere(
        400, "current_target", plan.stage_targets[stage_index],
        0.022, rgba(1.0, 0.42, 0.08, 1.0)));

    // 让 RViz 左上方状态文字显示当前具体阶段，例如 Sample 3 / beaker operation。
    if (stage_index < plan.stage_labels.size()) {
      displayed_status += " | " + plan.stage_labels[stage_index];
    }
  }

  array.markers.push_back(make_sphere(
      500, "ee_current", ee_pose, 0.018, rgba(0.10, 0.95, 0.20, 1.0)));

  // 文字放在桌面前方，避免覆盖 2×3 托盘和侧边烧杯。
  visualization_msgs::msg::Marker text;
  text.header.frame_id = "world";
  text.header.stamp = node_->now();
  text.ns = "status_text";
  text.id = 600;
  text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text.action = visualization_msgs::msg::Marker::ADD;
  text.pose.position.x = plan.scene.table_center.x - 0.08;
  text.pose.position.y = plan.scene.table_center.y - 0.27;
  text.pose.position.z = plan.scene.table_center.z + 0.24;
  text.pose.orientation.w = 1.0;
  text.scale.z = 0.035;
  text.color = rgba(0.95, 0.95, 0.95, 1.0);
  text.text = displayed_status;
  array.markers.push_back(text);

  marker_pub_->publish(array);
}

}  // namespace lab_arm_task_3d
