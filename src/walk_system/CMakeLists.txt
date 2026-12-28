cmake_minimum_required(VERSION 3.5)

find_package(qpOASES REQUIRED)
find_package(urdfdom REQUIRED)

add_library(walk_system STATIC
    robot_config.cpp
    mechanics_controller.cpp
    robot_state_estimator.cpp
    gait_scheduler.cpp

    dynamic_walk_system/dynamic_walk_system.cpp
    dynamic_walk_system/swing_trajectory_controller.cpp
    dynamic_walk_system/mpc_controller.cpp
    dynamic_walk_system/foot_contact_estimator.cpp

    static_walk_system/static_walk_system.cpp
    static_walk_system/foot_trajectory_controller.cpp
)

target_include_directories(walk_system PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(walk_system PUBLIC qpOASES urdfdom::urdfdom_model pluto_common)

target_compile_options(walk_system PRIVATE -Werror=return-type)
target_link_options(walk_system PRIVATE -Wl,--no-undefined)