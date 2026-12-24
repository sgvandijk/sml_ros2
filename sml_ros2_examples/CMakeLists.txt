cmake_minimum_required(VERSION 3.10)
project(sml_ros2_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(boost_sml_vendor REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sml_ros2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# The state machines: headers that need no ROS. Of sml_ros2, they only use
# call.hpp, which doesn't either.
add_library(example_machines INTERFACE)
target_include_directories(example_machines INTERFACE include)
target_link_libraries(example_machines INTERFACE
  boost_sml_vendor::boost_sml_vendor sml_ros2::sml_ros2)

add_executable(speed_limiter src/speed_limiter_node.cpp)
target_link_libraries(speed_limiter
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(drive_mode src/drive_mode_node.cpp)
target_link_libraries(drive_mode
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS})

add_executable(motor_enabler src/motor_enabler_node.cpp)
target_link_libraries(motor_enabler
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${std_srvs_TARGETS})

add_executable(docking_server src/docking_server_node.cpp)
target_link_libraries(docking_server
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${nav2_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(battery_manager src/battery_manager_node.cpp)
target_link_libraries(battery_manager
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS})

add_executable(recovery src/recovery_node.cpp)
target_link_libraries(recovery
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS})

add_executable(patrol src/patrol_node.cpp)
target_link_libraries(patrol
  example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

add_executable(simulated_robot src/simulated_robot_node.cpp)
target_link_libraries(simulated_robot
  rclcpp::rclcpp rclcpp_action::rclcpp_action tf2_ros::tf2_ros ${geometry_msgs_TARGETS}
  ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

install(
  TARGETS speed_limiter drive_mode motor_enabler docking_server battery_manager recovery patrol
    simulated_robot
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_speed_limiter test/test_speed_limiter.cpp)
  target_link_libraries(test_speed_limiter example_machines)

  ament_add_gtest(test_drive_mode test/test_drive_mode.cpp)
  target_link_libraries(test_drive_mode example_machines)

  ament_add_gtest(test_motor_enabler test/test_motor_enabler.cpp)
  target_link_libraries(test_motor_enabler example_machines)

  ament_add_gtest(test_docking test/test_docking.cpp)
  target_link_libraries(test_docking example_machines)

  ament_add_gtest(test_battery_manager test/test_battery_manager.cpp)
  target_link_libraries(test_battery_manager example_machines)

  ament_add_gtest(test_recovery test/test_recovery.cpp)
  target_link_libraries(test_recovery example_machines sml_ros2::sml_ros2)

  ament_add_gtest(test_patrol test/test_patrol.cpp)
  target_link_libraries(test_patrol example_machines sml_ros2::sml_ros2)

  # The nodes' wiring, against fake servers
  ament_add_gtest(test_battery_manager_node test/test_battery_manager_node.cpp)
  target_include_directories(test_battery_manager_node PRIVATE src)
  target_link_libraries(test_battery_manager_node
    example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS})

  ament_add_gtest(test_motor_enabler_node test/test_motor_enabler_node.cpp)
  target_include_directories(test_motor_enabler_node PRIVATE src)
  target_link_libraries(test_motor_enabler_node
    example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${std_srvs_TARGETS})

  ament_add_gtest(test_patrol_node test/test_patrol_node.cpp)
  target_include_directories(test_patrol_node PRIVATE src)
  target_link_libraries(test_patrol_node
    example_machines sml_ros2::sml_ros2 rclcpp::rclcpp ${geometry_msgs_TARGETS}
    ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

  ament_add_gtest(test_patrol_demo test/test_patrol_demo.cpp)
  target_include_directories(test_patrol_demo PRIVATE src)
  target_link_libraries(test_patrol_demo
    example_machines sml_ros2::sml_ros2 rclcpp::rclcpp rclcpp_action::rclcpp_action
    tf2_ros::tf2_ros ${geometry_msgs_TARGETS} ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS}
    ${std_srvs_TARGETS})
endif()

ament_package()
