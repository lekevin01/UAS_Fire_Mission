/**
 * @file main.cpp
 * @brief Connects to an aircraft and displays its reported state.
 */

#include "vehicle/vehicle.hpp"

#include <chrono>
#include <iostream>
#include <thread>

int main(int argc, char** argv)
{
    /*
     * Expect the program name and one connection URL.
     * Check before accessing argv[1].
     */
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <connection_url>\n"
                  << "Example: " << argv[0]
                  << " udpin://0.0.0.0:14540\n";
        return 1;
    }

    /*
     * Use the supplied URL so the connection can be selected
     * without changing and rebuilding the source.
     */
    Vehicle vehicle;

    if (!vehicle.connect(argv[1]))
    {
        std::cerr << "Vehicle setup failed\n";
        return 1;
    }

    std::cout << "Collecting local position updates for 10 seconds...\n";
    std::this_thread::sleep_for(std::chrono::seconds{10});

    /*
     * Verify the connection remains active, then inspect the
     * reported arming status and the stored position sample.
     */
    if (!vehicle.is_connected())
    {
        std::cerr << "Vehicle disconnected during observation\n";
        return 1;
    }

    std::cout << "PX4 reports armable: "
              << vehicle.is_armable() << '\n';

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