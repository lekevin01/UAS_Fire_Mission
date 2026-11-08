/**
 * @file    vehicle.cpp
 * @brief   PX4 vehicle interface built on MAVSDK.
 * @version 0.1
 * @date    2026-10-31
 */


#include "vehicle/vehicle.hpp"
 
#include <iostream>



Vehicle::Vehicle()
{
    // Constructor Nothing to do here.
}



bool Vehicle::configure_telemetry()
{
    // Request local position and velocity updates at 1 Hz.
    mavsdk::Telemetry::Result rate_result =
        telemetry_->set_rate_position_velocity_ned(1.0);

    if (rate_result != mavsdk::Telemetry::Result::Success)
    {
        std::cerr << "Setting local position update rate failed: "
                  << rate_result << '\n';
        return false;
    }


    // Define how to display each received local position update.
    auto on_position = [](mavsdk::Telemetry::PositionVelocityNed update)
    {
        std::cout << "Local position [m]: "
                  << "N=" << update.position.north_m
                  << ", E=" << update.position.east_m
                  << ", D=" << update.position.down_m
                  << '\n';
    };

    // Register the callback. MAVSDK calls it when updates arrive.
    telemetry_->subscribe_position_velocity_ned(on_position);


    return true;
}


bool Vehicle::connect(const std::string& url)
{
    // Opening the communication connection does not confirm that PX4 is present.
    mavsdk::ConnectionResult connection_result =
        mavsdk_.add_any_connection(url);

    if (connection_result != mavsdk::ConnectionResult::Success)
    {
        std::cerr << "Connection failed: " << connection_result << '\n';
        return false;
    }

    // Wait up to 3 seconds for an autopilot identified through MAVLink heartbeats.
    auto system = mavsdk_.first_autopilot(3.0);

    // An empty optional means discovery timed out; do not access its value.
    if (!system)
    {
        std::cerr << "Timed out waiting for system\n";
        return false;
    }

    // Retain the discovered aircraft for later Vehicle operations.
    system_ = system.value();

    // Associate both plugins with the discovered aircraft.
    action_ = std::make_unique<mavsdk::Action>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);

    // Complete telemetry setup before reporting connection success.
    if (!configure_telemetry())
    {
        return false;
    }

    return true;
}


