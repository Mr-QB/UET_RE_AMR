cmake_minimum_required(VERSION 3.16)
project(uet_amr_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
