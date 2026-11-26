cmake_minimum_required(VERSION 3.8)
project(uas_fire_mission)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(mission
    src/main.cpp
    src/vehicle.cpp
)

target_compile_features(mission PRIVATE cxx_std_17)
target_compile_options(mission PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(mission PRIVATE include)
ament_target_dependencies(mission rclcpp px4_msgs)

# Install where ros2 run searches for this package's executables.
install(TARGETS mission DESTINATION lib/${PROJECT_NAME})

ament_package()
