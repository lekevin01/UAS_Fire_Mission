cmake_minimum_required(VERSION 3.23)
project(uas_fire_mission LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(MAVSDK 4.1.0 EXACT REQUIRED)
find_package(Threads REQUIRED)

add_executable(mission
    mission/src/main.cpp
    mission/src/mission/mission.cpp
    mission/src/vehicle/vehicle.cpp
)

target_include_directories(mission PRIVATE mission/src)
target_link_libraries(mission PRIVATE MAVSDK::mavsdk Threads::Threads)
target_compile_options(mission PRIVATE -Wall -Wextra -Wpedantic)
