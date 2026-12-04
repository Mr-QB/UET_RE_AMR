cmake_minimum_required(VERSION 3.16)
project(uet_amr_protocol VERSION 0.1.0 LANGUAGES CXX)

# The AMR link protocol: C++17, no exceptions, no RTTI, no heap, no dependencies.
# Used by the ESP32 and ROS 2.
#
# Built standalone (cmake -S common/protocol) it makes the library and the tests. Built by colcon it is an
# ordinary ROS package that the other packages depend on; the tests are then off unless asked for.

find_package(ament_cmake QUIET)

if(ament_cmake_FOUND)
  set(UET_AMR_PROTOCOL_TESTS_DEFAULT OFF)
else()
  set(UET_AMR_PROTOCOL_TESTS_DEFAULT ${PROJECT_IS_TOP_LEVEL})
endif()
option(UET_AMR_PROTOCOL_BUILD_TESTS "Build the unit tests" ${UET_AMR_PROTOCOL_TESTS_DEFAULT})
option(UET_AMR_PROTOCOL_SANITIZE "Build the tests with AddressSanitizer and UBSan" OFF)

add_library(uet_amr_protocol STATIC
  src/frame.cpp
  src/parser.cpp
  src/payloads.cpp
  src/sequence.cpp
  src/timestamp.cpp)
add_library(uet_amr_protocol::uet_amr_protocol ALIAS uet_amr_protocol)

target_include_directories(uet_amr_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(uet_amr_protocol PUBLIC cxx_std_17)
set_target_properties(uet_amr_protocol PROPERTIES
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON)
# The shared settings live one level up (common/config.yaml) and are copied into config.hpp by
# scripts/gen_config.py (./amr gen-config). Refuse to build with a header that is out of date, so the C++ and the
# ROS configuration (read from the YAML) can never disagree. Resolve the real path, so this also
# works when colcon reaches this folder through the symlink in ros2/src.
get_filename_component(protocol_real_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
set(common_dir "${protocol_real_dir}/..")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${common_dir}/config.yaml")
set(gen_config_script "${common_dir}/../scripts/gen_config.py")
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_FOUND AND EXISTS "${gen_config_script}")
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -B "${gen_config_script}" --check
    RESULT_VARIABLE config_check_result
    ERROR_VARIABLE config_check_message)
  if(NOT config_check_result EQUAL 0)
    message(FATAL_ERROR "${config_check_message}")
  endif()
else()
  message(WARNING "Cannot check that config.hpp matches config.yaml: no Python 3 or no ${gen_config_script}")
endif()

# The embedded targets build without exceptions and RTTI; build the library the same way here so a
# slip shows up on the host.
target_compile_options(uet_amr_protocol PRIVATE
  -fno-exceptions -fno-rtti
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wold-style-cast -Wcast-qual)

if(UET_AMR_PROTOCOL_BUILD_TESTS)
  enable_testing()

  add_executable(uet_amr_protocol_tests
    tests/test_main.cpp
    tests/test_frame.cpp
    tests/test_golden.cpp
    tests/test_parser.cpp
    tests/test_payloads.cpp
    tests/test_robot.cpp
    tests/test_sequence.cpp
    tests/test_soak.cpp
    tests/test_timestamp.cpp)
  target_link_libraries(uet_amr_protocol_tests PRIVATE uet_amr_protocol)
  target_compile_definitions(uet_amr_protocol_tests PRIVATE
    UET_AMR_VECTORS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/vectors")
  set_target_properties(uet_amr_protocol_tests PROPERTIES CXX_EXTENSIONS OFF)
  target_compile_options(uet_amr_protocol_tests PRIVATE -Wall -Wextra -Wpedantic)

  if(UET_AMR_PROTOCOL_SANITIZE)
    target_compile_options(uet_amr_protocol PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_compile_options(uet_amr_protocol_tests PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(uet_amr_protocol_tests PRIVATE -fsanitize=address,undefined)
  endif()

  add_test(NAME unit_tests COMMAND uet_amr_protocol_tests)

  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND)
    add_test(NAME golden_vectors_up_to_date
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_golden.py --check)
    add_test(NAME config_header_up_to_date
      COMMAND ${Python3_EXECUTABLE} ${gen_config_script} --check)
  endif()
endif()

if(ament_cmake_FOUND)
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
  install(FILES "${common_dir}/config.yaml" DESTINATION share/${PROJECT_NAME})
  install(TARGETS uet_amr_protocol
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_package()
endif()
