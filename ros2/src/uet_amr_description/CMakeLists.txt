cmake_minimum_required(VERSION 3.16)
project(uet_amr_description)

find_package(ament_cmake REQUIRED)
find_package(uet_amr_protocol REQUIRED)

# The wheel radius and separation are defined once, in common/config.yaml (uet_amr_protocol installs it),
# because the ESP32 firmware needs them too. Read them from there, so the controller and the URDF use
# the same numbers.
get_target_property(protocol_include uet_amr_protocol::uet_amr_protocol INTERFACE_INCLUDE_DIRECTORIES)
set(shared_config "${protocol_include}/../../share/uet_amr_protocol/config.yaml")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${shared_config}")

function(read_setting name result)
  file(STRINGS "${shared_config}" line REGEX "^${name}:")
  if(NOT line MATCHES "^${name}: *([0-9.]+)")
    message(FATAL_ERROR "Cannot read ${name} from ${shared_config}")
  endif()
  set(${result} "${CMAKE_MATCH_1}" PARENT_SCOPE)
endfunction()

read_setting(wheel_radius wheel_radius)
read_setting(wheel_separation wheel_separation)

set(geometry_file "${CMAKE_CURRENT_BINARY_DIR}/robot_geometry.yaml")
file(WRITE "${geometry_file}"
  "# Generated from common/config.yaml: edit the numbers there.\n"
  "diff_drive_controller:\n"
  "  ros__parameters:\n"
  "    wheel_radius: ${wheel_radius}\n"
  "    wheel_separation: ${wheel_separation}\n")

install(DIRECTORY launch meshes urdf DESTINATION share/${PROJECT_NAME})
install(FILES "${geometry_file}" DESTINATION share/${PROJECT_NAME}/config)

ament_package()
