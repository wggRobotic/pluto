cmake_minimum_required(VERSION 3.5)

add_library(steadywin_cmd STATIC steadywin_cmd.cpp can_utils.cpp)

target_link_libraries(steadywin_cmd PUBLIC pluto_common)

target_compile_options(steadywin_cmd PRIVATE -Werror=return-type)
target_link_options(steadywin_cmd PRIVATE -Wl,--no-undefined)

add_library(pluto_robot STATIC robot.cpp)

target_link_libraries(pluto_robot PUBLIC walk_system ros_communicator steadywin_cmd)

target_compile_options(pluto_robot PRIVATE -Werror=return-type)
target_link_options(pluto_robot PRIVATE -Wl,--no-undefined)