cmake_minimum_required(VERSION 3.5)

find_package(pybind11 REQUIRED)

pybind11_add_module(pluto python_bindings.cpp)
target_link_libraries(pluto PRIVATE pluto_mujoco pluto_robot)