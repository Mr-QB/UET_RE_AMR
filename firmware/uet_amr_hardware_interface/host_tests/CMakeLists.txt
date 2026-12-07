cmake_minimum_required(VERSION 3.16)
project(uet_amr_gateway_tests LANGUAGES CXX)

# The gateway logic builds and runs on a PC, with no Arduino and no ESP32:
#   cmake -S firmware/uet_amr_hardware_interface/host_tests -B build && cmake --build build && ctest --test-dir build
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(../../../common/protocol protocol)

add_executable(gateway_tests
  test_gateway.cpp
  test_hover.cpp
  ../src/hover_motor_base.cpp
  ../src/hover_protocol.cpp
  ../lib/uet_amr_gateway/src/gateway.cpp)
target_include_directories(gateway_tests PRIVATE
  ../include
  ../../../common
  ../lib/uet_amr_gateway/include
  ../../../common/protocol/tests)
target_link_libraries(gateway_tests PRIVATE uet_amr_protocol)
target_compile_options(gateway_tests PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_test(NAME gateway COMMAND gateway_tests)
