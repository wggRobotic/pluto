set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(urdfdom REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(rsp rsp.cpp)

target_link_libraries(rsp PUBLIC rclcpp::rclcpp tf2_ros::tf2_ros urdfdom::urdfdom_model)

ament_target_dependencies(rsp PUBLIC
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
  trajectory_msgs
  nav_msgs
)
