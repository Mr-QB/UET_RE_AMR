cmake_minimum_required(VERSION 3.16)
project(uet_amr_base)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(imu_bias_corrector src/imu_bias_corrector.cpp)
target_compile_features(imu_bias_corrector PRIVATE cxx_std_17)
target_link_libraries(imu_bias_corrector
  rclcpp::rclcpp
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS})
target_compile_options(imu_bias_corrector PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS imu_bias_corrector DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
