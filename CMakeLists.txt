cmake_minimum_required(VERSION 3.16)
project(pid_controller VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(pid src/pid_controller.cpp)
add_library(pid::pid ALIAS pid)
target_include_directories(pid PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
if(MSVC)
  target_compile_options(pid PRIVATE /W4 /WX)
else()
  target_compile_options(pid PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

option(PID_BUILD_EXAMPLES "Build examples" ON)
option(PID_BUILD_TESTS "Build tests" ON)

if(PID_BUILD_EXAMPLES)
  add_executable(dc_motor_sim examples/dc_motor_sim.cpp)
  target_link_libraries(dc_motor_sim PRIVATE pid::pid)
endif()

if(PID_BUILD_TESTS)
  enable_testing()
  add_executable(test_pid tests/test_pid.cpp)
  target_link_libraries(test_pid PRIVATE pid::pid)
  add_test(NAME test_pid COMMAND test_pid)
endif()

install(TARGETS pid EXPORT pidTargets ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
