cmake_minimum_required(VERSION 3.10)
project(sml_ros2_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sml_ros2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(speed_limiter src/speed_limiter_node.cpp)
target_include_directories(speed_limiter PRIVATE include)
target_link_libraries(speed_limiter
  sml_ros2::sml_ros2 rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(drive_mode src/drive_mode_node.cpp)
target_include_directories(drive_mode PRIVATE include)
target_link_libraries(drive_mode
  sml_ros2::sml_ros2 rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS})

add_executable(motor_enabler src/motor_enabler_node.cpp)
target_include_directories(motor_enabler PRIVATE include)
target_link_libraries(motor_enabler sml_ros2::sml_ros2 rclcpp::rclcpp ${std_srvs_TARGETS})

add_executable(docking_server src/docking_server_node.cpp)
target_include_directories(docking_server PRIVATE include)
target_link_libraries(docking_server
  sml_ros2::sml_ros2 rclcpp::rclcpp ${nav2_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(battery_manager src/battery_manager_node.cpp)
target_include_directories(battery_manager PRIVATE include)
target_link_libraries(battery_manager
  sml_ros2::sml_ros2 rclcpp::rclcpp ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS})

install(
  TARGETS speed_limiter drive_mode motor_enabler docking_server battery_manager
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_speed_limiter test/test_speed_limiter.cpp)
  target_include_directories(test_speed_limiter PRIVATE include)
  target_link_libraries(test_speed_limiter sml_ros2::sml_ros2)

  ament_add_gtest(test_drive_mode test/test_drive_mode.cpp)
  target_include_directories(test_drive_mode PRIVATE include)
  target_link_libraries(test_drive_mode sml_ros2::sml_ros2)

  ament_add_gtest(test_motor_enabler test/test_motor_enabler.cpp)
  target_include_directories(test_motor_enabler PRIVATE include)
  target_link_libraries(test_motor_enabler sml_ros2::sml_ros2)

  ament_add_gtest(test_docking test/test_docking.cpp)
  target_include_directories(test_docking PRIVATE include)
  target_link_libraries(test_docking sml_ros2::sml_ros2)

  ament_add_gtest(test_battery_manager test/test_battery_manager.cpp)
  target_include_directories(test_battery_manager PRIVATE include)
  target_link_libraries(test_battery_manager sml_ros2::sml_ros2)
endif()

ament_package()
