cmake_minimum_required(VERSION 3.10)
project(kcan_sdk C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BUILD_PYTHON_LIB "Build PYTHON example target(s)" ON)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

add_library(kcan_sdk SHARED
  src/kcan_sdk.cpp
  src/od_table_builtin.cpp
)

# pthread
target_link_libraries(kcan_sdk pthread)

set_target_properties(kcan_sdk PROPERTIES
  OUTPUT_NAME "kalman_kcan"
  ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/lib
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/lib
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/lib
)

# Tests (link target name stays kcan_sdk)
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_monitor.cpp)
  add_executable(test_monitor kcan_test/test_monitor.cpp)
  target_link_libraries(test_monitor kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_position_command.cpp)
  add_executable(test_position_command kcan_test/test_position_command.cpp)
  target_link_libraries(test_position_command kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_read.cpp)
  add_executable(test_read kcan_test/test_read.cpp)
  target_link_libraries(test_read kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_write.cpp)
  add_executable(test_write kcan_test/test_write.cpp)
  target_link_libraries(test_write kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_joint_command.cpp)
  add_executable(test_joint_command kcan_test/test_joint_command.cpp)
  target_link_libraries(test_joint_command kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_joint_command_tutorial.cpp)
  add_executable(test_joint_command_tutorial kcan_test/test_joint_command_tutorial.cpp)
  target_link_libraries(test_joint_command_tutorial kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_read_tutorial.cpp)
  add_executable(test_read_tutorial kcan_test/test_read_tutorial.cpp)
  target_link_libraries(test_read_tutorial kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_write_tutorial.cpp)
  add_executable(test_write_tutorial kcan_test/test_write_tutorial.cpp)
  target_link_libraries(test_write_tutorial kcan_sdk)
endif()

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan_test/test_mirror.cpp)
  add_executable(test_mirror kcan_test/test_mirror.cpp)
  target_link_libraries(test_mirror kcan_sdk)
endif()

# -----------------------------
# Build python extension module
# -----------------------------
if(BUILD_PYTHON_LIB)
  find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
  find_package(pybind11 CONFIG REQUIRED)

  pybind11_add_module(kcan_sdk_py src/kcan_sdk_pybind.cpp)
  target_link_libraries(kcan_sdk_py PRIVATE kcan_sdk pthread)

  set_target_properties(kcan_sdk_py PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/python"
    BUILD_RPATH "\$ORIGIN"
    INSTALL_RPATH "\$ORIGIN"
  )
endif()


# UDP Bridge
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/kcan/kcan_udp_bridge.cpp)
  add_executable(kcan_udp_bridge kcan/kcan_udp_bridge.cpp)
  target_link_libraries(kcan_udp_bridge pthread)

  set_target_properties(kcan_udp_bridge PROPERTIES
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/kcan
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/kcan
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/kcan
  )
endif()
