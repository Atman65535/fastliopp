cmake_minimum_required(VERSION 4.0)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

add_executable(manif ./test.cpp)

target_link_libraries(manif Eigen3::Eigen pcl_common)
