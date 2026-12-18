set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(urdfdom REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

add_executable(rsp rsp.cpp)

target_link_libraries(rsp PUBLIC
  Eigen3::Eigen Sophus::Sophus
  rclcpp::rclcpp tf2_ros::tf2_ros
  urdfdom::urdfdom_model
)

ament_target_dependencies(rsp PUBLIC
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
)
