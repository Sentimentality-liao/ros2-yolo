cmake_minimum_required(VERSION 3.8)
project(up_down)

# ===== 编译选项 =====
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ===== ament =====
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# ===== ROS2 消息 =====
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# ===== TF2 =====
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ===== Boost =====
find_package(Boost REQUIRED COMPONENTS system)

# ===== 可执行文件 =====
add_executable(usart_control src/usart_control.cpp)

# ===== 依赖（和 cpp 一一对应）=====
ament_target_dependencies(
  usart_control
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# ===== Boost 链接 =====
target_link_libraries(
  usart_control
  Boost::system
)

# ===== 安装 =====
install(
  TARGETS usart_control
  DESTINATION lib/${PROJECT_NAME}
)

# ===== 测试（可保留）=====
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
