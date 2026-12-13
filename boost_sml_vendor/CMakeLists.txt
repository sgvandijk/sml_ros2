cmake_minimum_required(VERSION 3.10)
project(boost_sml_vendor)

find_package(ament_cmake REQUIRED)

add_library(boost_sml_vendor INTERFACE)
add_library(boost_sml_vendor::boost_sml_vendor ALIAS boost_sml_vendor)
target_compile_features(boost_sml_vendor INTERFACE cxx_std_14)
target_include_directories(boost_sml_vendor INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS boost_sml_vendor
  EXPORT export_${PROJECT_NAME}
)
install(
  FILES LICENSE_1_0.txt
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_targets(
  export_${PROJECT_NAME}
)

ament_package()
