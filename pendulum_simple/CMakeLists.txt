cmake_minimum_required(VERSION 3.8)
project(pendulum_simple)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Зависимости ROS 2 ──
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(rviz2 REQUIRED)

# ── Gazebo Harmonic через vendor-пакеты ──
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)

find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)

find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs10 REQUIRED)

find_package(gz_math_vendor REQUIRED)
find_package(gz-math7 REQUIRED)

# ═══════════════════════════════════════════════════════════
# Plugin library
# ═══════════════════════════════════════════════════════════
add_library(pendulum_simple_plugin SHARED
  plugins/pendulum_simple_plugin.cpp
)

# Include directories для своих заголовков
target_include_directories(pendulum_simple_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Линковка с ROS 2 (modern CMake стиль)
ament_target_dependencies(pendulum_simple_plugin PUBLIC
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

# Линковка с Gazebo
target_link_libraries(pendulum_simple_plugin PUBLIC
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
  gz-math7::gz-math7
)

# Установка плагина
install(TARGETS pendulum_simple_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# ═══════════════════════════════════════════════════════════
# Control node (ROS 2 executable)
# ═══════════════════════════════════════════════════════════
add_executable(pendulum_control src/pendulum_control.cpp)

target_include_directories(pendulum_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(pendulum_control
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

install(TARGETS pendulum_control
  DESTINATION lib/${PROJECT_NAME}
)

# ═══════════════════════════════════════════════════════════
# Установка ресурсов
# ═══════════════════════════════════════════════════════════
install(DIRECTORY
  launch
  urdf
  worlds  
  DESTINATION share/${PROJECT_NAME}
)

set_target_properties(pendulum_simple_plugin PROPERTIES
    INSTALL_RPATH_USE_LINK_PATH TRUE
)

# ═══════════════════════════════════════════════════════════
# Testing
# ═══════════════════════════════════════════════════════════
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# ═══════════════════════════════════════════════════════════
# Export
# ═══════════════════════════════════════════════════════════
ament_export_include_directories(include)
ament_export_libraries(pendulum_simple_plugin)
ament_export_dependencies(
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
)

ament_package()