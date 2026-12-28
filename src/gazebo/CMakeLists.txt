cmake_minimum_required(VERSION 3.5)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(controller_interface REQUIRED)

add_library(pluto_gazebo SHARED gz_controller_manager.cpp)

target_link_libraries(pluto_gazebo
    gz-sim8::gz-sim8
    gz-plugin2::register
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
    pluginlib::pluginlib
    controller_interface::controller_interface
)