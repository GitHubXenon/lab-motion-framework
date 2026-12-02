#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "lab_arm_task_3d/task_node.hpp"

// main.cpp 只做“启动程序”这一件事，不把运动学或可视化代码塞进入口函数。
int main(int argc, char * argv[])
{
  // 初始化 ROS 2 通信环境；argc/argv 允许 ROS 解析命令行 remap 等参数。
  rclcpp::init(argc, argv);

  // 创建我们的 ROS 节点对象。make_shared 会自动管理对象生命周期。
  auto node = std::make_shared<lab_arm_task_3d::LabArmTaskNode>();

  // spin 进入事件循环，让定时器回调持续执行并发布 JointState/MarkerArray。
  rclcpp::spin(node);

  // 节点退出后关闭 ROS 2。
  rclcpp::shutdown();
  return 0;
}
