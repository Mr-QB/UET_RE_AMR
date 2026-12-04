cmake_minimum_required(VERSION 3.16)
project(uet_amr_hardware)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(uet_amr_protocol REQUIRED)

add_library(uet_amr_hardware SHARED
  src/link.cpp
  src/serial_port.cpp
  src/uet_amr_system.cpp)
target_compile_features(uet_amr_hardware PUBLIC cxx_std_17)
target_include_directories(uet_amr_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(uet_amr_hardware PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  uet_amr_protocol::uet_amr_protocol
  ${diagnostic_msgs_TARGETS})
target_compile_options(uet_amr_hardware PRIVATE -Wall -Wextra -Wpedantic)

pluginlib_export_plugin_description_file(hardware_interface uet_amr_hardware.xml)

install(TARGETS uet_amr_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_link test/test_link.cpp)
  target_include_directories(test_link PRIVATE test)
  target_link_libraries(test_link uet_amr_hardware util)
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(uet_amr_hardware)
ament_package()
