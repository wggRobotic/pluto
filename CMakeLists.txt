cmake_minimum_required(VERSION 3.5)

project(pluto)

add_subdirectory(rsp)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)
find_package(qpOASES REQUIRED)
find_package(urdfdom REQUIRED)
find_package(mujoco REQUIRED)
find_package(glfw3 REQUIRED)
find_package(pybind11 REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_library(pluto_sim STATIC
    src/sim.cpp
    src/simulate_mod.cpp
    src/communicator.cpp

    src/control/robot_config.cpp
    src/control/leg_controller.cpp
    src/control/robot_state_estimator.cpp

    src/control/dynamic_walk_system/dynamic_walk_system.cpp
    src/control/dynamic_walk_system/gait_scheduler.cpp
    src/control/dynamic_walk_system/swing_trajectory_controller.cpp
    src/control/dynamic_walk_system/mpc_controller.cpp

    src/control/static_walk_system/static_walk_system.cpp
    src/control/static_walk_system/foot_trajectory_controller.cpp
)

target_include_directories(pluto_sim PRIVATE src/ src/common/)

target_link_libraries(pluto_sim PUBLIC
    Eigen3::Eigen Sophus::Sophus qpOASES
    urdfdom::urdfdom_model
    rclcpp::rclcpp
    mujoco::mujoco mujoco::libmujoco_simulate glfw
)

ament_target_dependencies(pluto_sim PUBLIC
  geometry_msgs
  sensor_msgs
  visualization_msgs
  std_msgs
  tf2_msgs
  trajectory_msgs
  nav_msgs
)

set_target_properties(pluto_sim PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES

    C_STANDARD 99
    C_STANDARD_REQUIRED ON

    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

target_compile_options(pluto_sim PRIVATE -Werror=return-type)
target_link_options(pluto_sim PRIVATE -Wl,--no-undefined)

pybind11_add_module(pluto src/python_bindings.cpp)
target_link_libraries(pluto PRIVATE pluto_sim)