cmake_minimum_required(VERSION 3.5)

find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(ros_communicator STATIC ros_communicator.cpp)
target_include_directories(ros_communicator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(ros_communicator PUBLIC
    rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle pluto_common

    geometry_msgs::geometry_msgs
    sensor_msgs::sensor_msgs
    std_msgs::std_msgs
    tf2_msgs::tf2_msgs
    trajectory_msgs::trajectory_msgs
    nav_msgs::nav_msgs
)

target_compile_options(ros_communicator PRIVATE -Werror=return-type)
target_link_options(ros_communicator PRIVATE -Wl,--no-undefined)