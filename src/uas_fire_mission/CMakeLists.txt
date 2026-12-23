# File: CMakeLists.txt
# Purpose: Build the entry point, flight sequence, and PX4 interface into mission.
# Reference: https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html

cmake_minimum_required(VERSION 3.8)
project(uas_fire_mission)

# Generate the compiler settings database used by clangd.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Load ROS build support, the C++ client library, and PX4's generated messages.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Custom state message published on /mission/state.
rosidl_generate_interfaces(${PROJECT_NAME}
    msg/MissionState.msg
    DEPENDENCIES std_msgs
)

# These source files form one executable: ros2 run uas_fire_mission mission.
add_executable(mission
    src/main.cpp
    src/mission.cpp
    src/vehicle.cpp
)

# Set this executable's language standard, warnings, includes, and dependencies.
target_compile_features(mission PRIVATE cxx_std_17)
target_compile_options(mission PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(mission PRIVATE include)
ament_target_dependencies(mission rclcpp px4_msgs std_msgs std_srvs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(mission "${cpp_typesupport_target}")

# Install where ros2 run searches for this package's executables.
install(TARGETS mission DESTINATION lib/${PROJECT_NAME})

# Install the launch file and editable mission profile where ROS can find them.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# Generate and install the metadata that registers this ROS package.
ament_package()
