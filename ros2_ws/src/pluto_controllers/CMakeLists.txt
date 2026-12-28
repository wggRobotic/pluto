cmake_minimum_required(VERSION 3.5)
project(pluto_controllers)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_subdirectory(../../.. ${CMAKE_BINARY_DIR}/pluto_build)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)

add_library(pluto_controllers SHARED src/walk_system_controller.cpp ../../../src/communicator.cpp)

target_link_libraries(pluto_controllers pluto_control)

ament_target_dependencies(pluto_controllers
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
  trajectory_msgs
  nav_msgs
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