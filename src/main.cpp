/**
 * @file main.cpp
 * @brief Connects to SITL and displays one stored position sample.
 */

#include "vehicle/vehicle.hpp"

#include <chrono>
#include <iostream>
#include <thread>

int main()
{
    /*
     * Connect and keep Vehicle alive while MAVSDK collects updates.
     * This temporary observation period will later be replaced by
     * mission execution.
     */
    Vehicle vehicle;

    if (!vehicle.connect("udpin://0.0.0.0:14540"))
    {
        std::cerr << "Vehicle setup failed\n";
        return 1;
    }

    std::cout << "Collecting local position updates for 10 seconds...\n";
    std::this_thread::sleep_for(std::chrono::seconds{10});

    /*
     * Read through Vehicle's public interface. The returned optional
     * is empty if no position sample has been stored.
     */
    auto position = vehicle.local_position();

    if (!position.has_value())
    {
        std::cerr << "No local position update received\n";
        return 1;
    }

    std::cout << "Latest local position [m]: "
              << "N=" << position.value().north_m
              << ", E=" << position.value().east_m
              << ", D=" << position.value().down_m
              << '\n';

    return 0;
}