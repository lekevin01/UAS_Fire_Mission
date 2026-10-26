# CMake for UAS

cmake_minimum_required(VERSION 3.23)
project(uas_fire_mission CXX)

find_package(MAVLink REQUIRED)

add_executable(mission src/main.cpp)
target_compile_features(mission PRIVATE cxx_std_11)

target_link_libraries(mission PRIVATE MAVLink::mavlink)