cmake_minimum_required(VERSION 3.5)
project(pluto_rviz_plugins)

set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(pluto_rviz_plugins SHARED
    src/plugin.cpp
    include/pluto_rviz_plugins/plugin.hpp
)

target_include_directories(pluto_rviz_plugins PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(pluto_rviz_plugins
    rclcpp
    rviz_common
    rviz_rendering
    pluginlib
    nav_msgs
    geometry_msgs
)

target_link_libraries(pluto_rviz_plugins Qt5::Widgets)

pluginlib_export_plugin_description_file(rviz_common pluto_rviz_plugins.xml)

install(TARGETS pluto_rviz_plugins
    EXPORT export_pluto_rviz_plugins
    LIBRARY DESTINATION lib
)

install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_pluto_rviz_plugins HAS_LIBRARY_TARGET)

ament_package()