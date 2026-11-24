/**
 * @file mission.cpp
 * @brief The MAVSDK example's flight sequence, separated from SDK access.
 * Source reference:
 * https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/takeoff_and_land/takeoff_and_land.cpp
 */

#include "mission/mission.hpp"
#include "vehicle/vehicle.hpp"

#include <chrono>
#include <iostream>
#include <thread>

/* Same short names used in the official example. Durations are host seconds. */
using std::chrono::seconds;
using std::chrono::steady_clock;
using std::this_thread::sleep_for;

Mission::Mission(Vehicle& vehicle)
    : vehicle_(vehicle)
{
}

bool Mission::run()
{
    std::cout << "Starting the SITL takeoff/hover/land lesson\n";

    if (!wait_until_ready())
    {
        return false;
    }

    std::cout << "Arming...\n";
    if (!vehicle_.arm())
    {
        return false;
    }

    std::cout << "Taking off using PX4's configured altitude...\n";
    if (!vehicle_.takeoff())
    {
        /* The arm request succeeded, so attempt landing after a takeoff error. */
        land_and_wait();
        return false;
    }

    if (!wait_for_takeoff())
    {
        /* Keep a pilot/failsafe mode change. Recover only from our expected modes. */
        if (vehicle_.is_connected()
            && (vehicle_.is_taking_off() || vehicle_.is_holding()))
        {
            land_and_wait();
        }
        return false;
    }

    if (!hover())
    {
        return false;
    }

    return land_and_wait();
}

bool Mission::wait_until_ready()
{
    std::cout << "Waiting for vehicle health...\n";
    const auto deadline = steady_clock::now() + seconds(60);

    /*
     * The example uses health_all_ok(). This includes global/home checks and
     * suits standard SITL; it is deliberately not a GPS-denied readiness test.
     * Bound the wait so missing health does not hang the program indefinitely.
     */
    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected())
        {
            std::cerr << "Vehicle disconnected before flight\n";
            return false;
        }
        if (vehicle_.health_all_ok())
        {
            break;
        }
        sleep_for(seconds(1));
    }

    if (!vehicle_.health_all_ok())
    {
        std::cerr << "Vehicle health did not become ready within 60 seconds\n";
        return false;
    }
    if (vehicle_.is_armed() || vehicle_.is_in_air())
    {
        std::cerr << "Start this lesson with SITL grounded and disarmed\n";
        return false;
    }

    /*
     * Like the current official example, request Hold before arming.
     * Check armability after this request: a previous Land mode can prevent it.
     */
    std::cout << "Switching to Hold...\n";
    if (!vehicle_.hold())
    {
        return false;
    }

    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected() || vehicle_.is_armed() || vehicle_.is_in_air())
        {
            std::cerr << "Vehicle state changed before arming\n";
            return false;
        }
        if (vehicle_.health_all_ok() && vehicle_.is_armable() && vehicle_.is_holding())
        {
            return true;
        }
        sleep_for(seconds(1));
    }

    std::cerr << "Arming readiness/Hold was not confirmed within 60 seconds\n";
    return false;
}

bool Mission::wait_for_takeoff()
{
    /* An accepted takeoff command does not mean the aircraft has reached hover. */
    const auto deadline = steady_clock::now() + seconds(45);
    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected())
        {
            std::cerr << "Connection lost during takeoff; check PX4/QGroundControl\n";
            return false;
        }
        if (vehicle_.is_in_air() && vehicle_.is_holding())
        {
            return true;
        }
        if (!vehicle_.is_taking_off() && !vehicle_.is_holding())
        {
            std::cerr << "Flight mode changed; leaving control with PX4/pilot\n";
            return false;
        }
        sleep_for(seconds(1));
    }

    std::cerr << "Takeoff completion was not observed within 45 seconds\n";
    return false;
}

bool Mission::hover()
{
    std::cout << "Hovering for 5 seconds...\n";
    const auto deadline = steady_clock::now() + seconds(5);
    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected() || !vehicle_.is_armed()
            || !vehicle_.is_in_air() || !vehicle_.is_holding())
        {
            std::cerr << "Hover state changed; check PX4/QGroundControl\n";
            return false;
        }
        sleep_for(seconds(1));
    }
    return true;
}

bool Mission::land_and_wait()
{
    if (!vehicle_.is_connected()
        || (!vehicle_.is_holding() && !vehicle_.is_taking_off() && !vehicle_.is_landing()))
    {
        std::cerr << "Connection/mode changed before landing; check PX4/QGroundControl\n";
        return false;
    }

    std::cout << "Landing...\n";
    if (!vehicle_.land())
    {
        return false;
    }

    /*
     * Follow the example's in-air check and also wait for automatic disarming.
     * A land-command ACK alone is not landing confirmation. Telemetry getters
     * return cached values, so this is a basic SITL completion check.
     */
    const auto deadline = steady_clock::now() + seconds(90);
    bool landing_mode_seen = false;
    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected())
        {
            std::cerr << "Connection lost; landing cannot be confirmed\n";
            return false;
        }
        if (vehicle_.is_landing())
        {
            landing_mode_seen = true;
        }
        if (landing_mode_seen && !vehicle_.is_in_air() && !vehicle_.is_armed())
        {
            std::cout << "Landed and disarmed. Mission finished.\n";
            return true;
        }
        if (!vehicle_.is_landing() && !vehicle_.is_holding() && !vehicle_.is_taking_off())
        {
            std::cerr << "Flight mode changed during landing; leaving control with PX4/pilot\n";
            return false;
        }
        sleep_for(seconds(1));
    }

    std::cerr << "Landing/disarming was not confirmed within 90 seconds\n";
    return false;
}
