cmake_minimum_required(VERSION 3.5)

project(pluto)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_MESSAGE_LOG_LEVEL WARNING)

set(OUTPUT_DIR "${CMAKE_BINARY_DIR}/bin")

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${OUTPUT_DIR})
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${OUTPUT_DIR})
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${OUTPUT_DIR})

###########################
#-- walk control system --#
###########################

find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(qpOASES REQUIRED)
find_package(urdfdom REQUIRED)

add_library(pluto_control STATIC
    src/control/robot_config.cpp
    src/control/mechanics_controller.cpp
    src/control/robot_state_estimator.cpp
    src/control/gait_scheduler.cpp

    src/control/dynamic_walk_system/dynamic_walk_system.cpp
    src/control/dynamic_walk_system/swing_trajectory_controller.cpp
    src/control/dynamic_walk_system/mpc_controller.cpp
    src/control/dynamic_walk_system/foot_contact_estimator.cpp

    src/control/static_walk_system/static_walk_system.cpp
    src/control/static_walk_system/foot_trajectory_controller.cpp
)

target_include_directories(pluto_control PUBLIC src/ src/common/)

target_link_libraries(pluto_control PUBLIC
    Eigen3::Eigen Sophus::Sophus qpOASES
    urdfdom::urdfdom_model
)

target_compile_options(pluto_control PRIVATE -Werror=return-type)
target_link_options(pluto_control PRIVATE -Wl,--no-undefined)

###########################
#--- Mujoco Simulation ---#
###########################

option(BUILD_MUJOCOC "" ON)

if(BUILD_MUJOCOC)

find_package(mujoco REQUIRED)
find_package(glfw3 REQUIRED)
find_package(pybind11 REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(pluto_sim STATIC
    src/sim.cpp
    src/simulate_mod.cpp
    src/communicator.cpp
)

target_include_directories(pluto_sim PRIVATE src/ src/common/)

target_link_libraries(pluto_sim PUBLIC
    mujoco::mujoco mujoco::libmujoco_simulate glfw pluto_control

    rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle

    geometry_msgs::geometry_msgs
    sensor_msgs::sensor_msgs
    std_msgs::std_msgs
    tf2_msgs::tf2_msgs
    trajectory_msgs::trajectory_msgs
    nav_msgs::nav_msgs
)

target_compile_options(pluto_sim PRIVATE -Werror=return-type)
target_link_options(pluto_sim PRIVATE -Wl,--no-undefined)

pybind11_add_module(pluto src/python_bindings.cpp)
target_link_libraries(pluto PRIVATE pluto_sim)

endif()

###########################
#----- Gazebo Plugin -----#
###########################

option(BUILD_GAZEBO "" ON)

if(BUILD_GAZEBO)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)

add_library(pluto_gazebo SHARED src/gz_controller_manager.cpp)

target_link_libraries(pluto_gazebo
    gz-sim8::gz-sim8
    gz-plugin2::register
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
    pluginlib::pluginlib
    controller_interface::controller_interface
)

endif()

###########################
#- Robot State Publisher -#
###########################

option(BUILD_RSP "" ON)

if(BUILD_RSP)

find_package(urdfdom REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)

find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

add_executable(rsp src/rsp.cpp)

target_link_libraries(rsp PUBLIC
  Eigen3::Eigen Sophus::Sophus
  rclcpp::rclcpp tf2_ros::tf2_ros
  urdfdom::urdfdom_model

  geometry_msgs::geometry_msgs
  sensor_msgs::sensor_msgs
  std_msgs::std_msgs
  tf2_msgs::tf2_msgs
)

endif()