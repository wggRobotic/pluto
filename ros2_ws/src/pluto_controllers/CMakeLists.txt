cmake_minimum_required(VERSION 3.5)
project(pluto_controllers)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_subdirectory(../../../src/pluto_common ${CMAKE_BINARY_DIR}/pluto_build/pluto_common)
add_subdirectory(../../../src/walk_system ${CMAKE_BINARY_DIR}/pluto_build/walk_system)
add_subdirectory(../../../src/ros_communicator ${CMAKE_BINARY_DIR}/pluto_build/ros_communicator)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)

add_library(pluto_controllers SHARED src/walk_system_controller.cpp)

target_link_libraries(pluto_controllers PUBLIC walk_system ros_communicator)

ament_target_dependencies(pluto_controllers PUBLIC
  rclcpp
  pluginlib
  controller_interface
)

ament_export_libraries(pluto_controllers)

install(TARGETS pluto_controllers
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES pluto_controllers.xml DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(controller_interface pluto_controllers.xml)

ament_package()