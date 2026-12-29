cmake_minimum_required(VERSION 3.5)

project(pluto)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_MESSAGE_LOG_LEVEL WARNING)

set(OUTPUT_DIR "${CMAKE_BINARY_DIR}/bin")

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${OUTPUT_DIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${OUTPUT_DIR})

add_subdirectory(src/pluto_common)
add_subdirectory(src/walk_system)
add_subdirectory(src/ros_communicator)
add_subdirectory(src/robot)
add_subdirectory(src/mujoco)
add_subdirectory(src/python)
add_subdirectory(src/gazebo)
add_subdirectory(src/rsp)