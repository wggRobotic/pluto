cmake_minimum_required(VERSION 3.5)

find_package(mujoco REQUIRED)
find_package(glfw3 REQUIRED)
find_package(pybind11 REQUIRED)

add_library(pluto_mujoco STATIC sim.cpp simulate_mod.cpp)

target_link_libraries(pluto_mujoco PUBLIC
    mujoco::mujoco mujoco::libmujoco_simulate glfw
    walk_system ros_communicator
)

target_compile_options(pluto_mujoco PRIVATE -Werror=return-type)
target_link_options(pluto_mujoco PRIVATE -Wl,--no-undefined)
