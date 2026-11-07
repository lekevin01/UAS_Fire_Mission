# CMakeList for UAS

cmake_minimum_required(VERSION 3.23)
project(uas_fire_mission CXX)

find_package(MAVSDK REQUIRED)

add_library(mission_core STATIC)
target_sources(mission_core PRIVATE src/vehicle/vehicle.cpp)
target_include_directories(mission_core PUBLIC src)
target_compile_features(mission_core PUBLIC cxx_std_20)
target_link_libraries(mission_core PUBLIC MAVSDK::mavsdk)

add_executable(mission src/main.cpp)
target_link_libraries(mission PRIVATE mission_core)