cmake_minimum_required(VERSION 3.5)
project(robot_gui)

# 默认为 C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Qt5 配置
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# 查找依赖包（Foxy版本）
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets)

# 包含目录
include_directories(
  include
  ${CMAKE_CURRENT_BINARY_DIR}
)

# UI 文件目录
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)

# 源文件
set(SOURCES
  src/main.cpp
  src/main_window.cpp
  src/ros_node.cpp
)

# 头文件
set(HEADERS
  include/robot_gui/main_window.hpp
  include/robot_gui/ros_node.hpp
)

# UI 文件
set(UIS
  ui/main_window.ui
)

# 创建可执行文件
add_executable(robot_gui 
  ${SOURCES} 
  ${HEADERS} 
  ${UIS}
)

# 添加 ROS2 依赖
ament_target_dependencies(robot_gui
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  cv_bridge
)

# 链接 Qt5 库
target_link_libraries(robot_gui
  Qt5::Core
  Qt5::Gui
  Qt5::Widgets
)

# 安装
install(TARGETS
  robot_gui
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()