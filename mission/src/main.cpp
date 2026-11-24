/**
 * @file main.cpp
 * @brief Connects and either observes state or starts the SITL flight lesson.
 */

#include "vehicle/vehicle.hpp"
#include "mission/mission.hpp"

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    /*
     * A URL alone keeps your original observation behavior.
     * The optional --fly argument explicitly starts the takeoff/square/land test.
     * Validate the argument count before accessing argv entries.
     */
    if ((argc != 2 && argc != 3)
        || (argc == 3 && std::string(argv[2]) != "--fly"))
    {
        std::cerr << "Usage: " << argv[0] << " <connection_url> [--fly]\n"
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

    if (argc == 3)
    {
        Mission mission(vehicle);
        return mission.run() ? 0 : 1;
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
