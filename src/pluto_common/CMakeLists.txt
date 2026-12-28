cmake_minimum_required(VERSION 3.5)

find_package(Eigen3 REQUIRED)
find_package(Sophus REQUIRED)

add_library(pluto_common INTERFACE)

target_include_directories(pluto_common INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(pluto_common INTERFACE Eigen3::Eigen Sophus::Sophus)