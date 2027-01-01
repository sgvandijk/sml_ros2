cmake_minimum_required(VERSION 3.10)
project(sml_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(boost_sml_vendor REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sml_ros2_interfaces REQUIRED)

add_library(sml_ros2 INTERFACE)
add_library(sml_ros2::sml_ros2 ALIAS sml_ros2)
target_compile_features(sml_ros2 INTERFACE cxx_std_17)
target_include_directories(sml_ros2 INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(sml_ros2 INTERFACE
  boost_sml_vendor::boost_sml_vendor
  rclcpp::rclcpp rclcpp_action::rclcpp_action
  ${sml_ros2_interfaces_TARGETS})

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS sml_ros2
  EXPORT export_${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_logger test/test_logger.cpp)
  target_link_libraries(test_logger sml_ros2)

  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  ament_add_gtest(test_inputs test/test_inputs.cpp)
  target_link_libraries(test_inputs sml_ros2 ${std_msgs_TARGETS} ${std_srvs_TARGETS})

  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_timers test/test_timers.cpp)
  target_link_libraries(test_timers sml_ros2 ${rosgraph_msgs_TARGETS})

  ament_add_gtest(test_machine test/test_machine.cpp)
  target_link_libraries(test_machine sml_ros2)

  ament_add_gtest(test_diagram test/test_diagram.cpp)
  target_link_libraries(test_diagram sml_ros2)

  ament_add_gtest(test_call test/test_call.cpp)
  target_link_libraries(test_call sml_ros2)

  ament_add_gtest(test_state_entry test/test_state_entry.cpp)
  target_link_libraries(test_state_entry sml_ros2)

  ament_add_gtest(test_inspection test/test_inspection.cpp)
  target_link_libraries(test_inspection sml_ros2)

  ament_add_gtest(test_service_trigger test/test_service_trigger.cpp)
  target_link_libraries(test_service_trigger sml_ros2 ${std_srvs_TARGETS})

  find_package(example_interfaces REQUIRED)
  ament_add_gtest(test_action_trigger test/test_action_trigger.cpp)
  target_link_libraries(test_action_trigger sml_ros2 ${example_interfaces_TARGETS})

  ament_add_gtest(test_action_server test/test_action_server.cpp)
  target_link_libraries(test_action_server sml_ros2 ${example_interfaces_TARGETS})

  find_package(rclcpp_lifecycle REQUIRED)
  ament_add_gtest(test_pause test/test_pause.cpp)
  target_link_libraries(test_pause
    sml_ros2 rclcpp_lifecycle::rclcpp_lifecycle ${example_interfaces_TARGETS} ${std_srvs_TARGETS})

  ament_add_gtest(test_testing test/test_testing.cpp)
  target_link_libraries(test_testing sml_ros2)

  ament_add_gtest(test_fake_servers test/test_fake_servers.cpp)
  target_link_libraries(test_fake_servers sml_ros2 ${example_interfaces_TARGETS} ${std_srvs_TARGETS})

  ament_add_gtest(test_sml_assumptions test/test_sml_assumptions.cpp)
  target_link_libraries(test_sml_assumptions boost_sml_vendor::boost_sml_vendor)
endif()

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_dependencies(
  boost_sml_vendor
  rclcpp
  rclcpp_action
  sml_ros2_interfaces
)
ament_export_targets(
  export_${PROJECT_NAME}
)

ament_package()
