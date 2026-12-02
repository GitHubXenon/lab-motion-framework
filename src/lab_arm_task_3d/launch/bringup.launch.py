from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    # ROS 安装后，get_package_share_directory 会返回 install/share 下的包目录。
    # 因此这里读取的是 colcon 安装过的 URDF 和 RViz 配置，不是随便猜的相对路径。
    package_share = get_package_share_directory('lab_arm_task_3d')
    urdf_path = os.path.join(package_share, 'urdf', 'lab_arm_task.urdf')
    rviz_path = os.path.join(package_share, 'rviz', 'lab_arm_task.rviz')

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    return LaunchDescription([
        # 在 Ubuntu GNOME + Wayland 环境下优先让 Qt 使用 X11/XWayland 后端，
        # 这是 RViz 鼠标相机工具交互异常时的兼容设置，不影响机器人坐标。
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),

        # 读取 URDF，并根据 /joint_states 发布 /tf 和 /tf_static。
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),

        # 任务规划和动画节点：发布 /joint_states 与 /scene_markers。
        Node(
            package='lab_arm_task_3d',
            executable='lab_arm_task_3d_node',
            name='lab_arm_task_3d_node',
            output='screen',
        ),

        # -d 强制使用随包安装的 RViz 配置，默认打开 Grid/TF/RobotModel/MarkerArray。
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
        ),
    ])
