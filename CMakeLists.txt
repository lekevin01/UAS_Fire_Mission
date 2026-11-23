cmake_minimum_required(VERSION 3.23)
project(uas_fire_mission LANGUAGES CXX)

option(UAS_BUILD_APP "Build the MAVSDK-connected mission executable" ON)
option(UAS_BUILD_TESTS "Build deterministic mission/CLI tests" ON)

find_package(Threads REQUIRED)

add_library(flight_logic STATIC
    mission/src/mission/flight_mission.cpp
    mission/src/app/options.cpp
)
target_include_directories(flight_logic PUBLIC mission/src)
target_compile_features(flight_logic PUBLIC cxx_std_20)
target_link_libraries(flight_logic PUBLIC Threads::Threads)

if(UAS_BUILD_APP)
    find_package(MAVSDK 4.1.0 EXACT REQUIRED)
    add_library(mission_core STATIC mission/src/vehicle/vehicle.cpp)
    target_include_directories(mission_core PUBLIC mission/src)
    target_compile_features(mission_core PUBLIC cxx_std_20)
    target_link_libraries(mission_core PUBLIC MAVSDK::mavsdk flight_logic)

    add_executable(mission mission/src/main.cpp)
    target_link_libraries(mission PRIVATE mission_core)
endif()

if(UAS_BUILD_TESTS)
    enable_testing()
    add_executable(mission_tests tests/mission_tests.cpp)
    target_link_libraries(mission_tests PRIVATE flight_logic)
    add_test(NAME mission_logic COMMAND mission_tests)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(flight_logic PRIVATE -Wall -Wextra -Wpedantic)
    if(TARGET mission_core)
        target_compile_options(mission_core PRIVATE -Wall -Wextra -Wpedantic)
        target_compile_options(mission PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(TARGET mission_tests)
        target_compile_options(mission_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endif()
