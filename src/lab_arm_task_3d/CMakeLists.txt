cmake_minimum_required(VERSION 3.8)
project(lab_arm_task_3d)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

include_directories(include)

add_library(${PROJECT_NAME}_core
  src/task_planner.cpp
  src/visualization_publisher.cpp
)
ament_target_dependencies(${PROJECT_NAME}_core
  rclcpp
  sensor_msgs
  visualization_msgs
  geometry_msgs
  std_msgs
)

add_executable(${PROJECT_NAME}_node
  src/main.cpp
  src/task_node.cpp
)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  sensor_msgs
  visualization_msgs
  geometry_msgs
  std_msgs
  std_srvs
)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)

add_executable(planner_smoke_test tests/planner_smoke_test.cpp)
target_link_libraries(planner_smoke_test ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node planner_smoke_test
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch urdf rviz scripts tests
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
