/**
 * @file mission.cpp
 * @brief The MAVSDK example's flight sequence, separated from SDK access.
 * Source reference:
 * https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/takeoff_and_land/takeoff_and_land.cpp
 * Offboard reference:
 * https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/offboard/offboard.cpp
 * API: https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_offboard.html
 */

#include "mission/mission.hpp"
#include "vehicle/vehicle.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

/* Same short names used in the official example. Durations are host seconds. */
using std::chrono::seconds;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using std::this_thread::sleep_for;

Mission::Mission(Vehicle& vehicle)
    : vehicle_(vehicle)
{
}

bool Mission::run()
{
    std::cout << "Starting the SITL takeoff/square/land test\n";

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

    if (!fly_square())
    {
        /* Recover while still in our Offboard mode; respect other mode changes. */
        if (vehicle_.is_connected() && vehicle_.is_offboard())
        {
            land_and_wait();
        }
        vehicle_.release_offboard();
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

bool Mission::fly_square()
{
    auto position = vehicle_.local_position();
    auto yaw = vehicle_.yaw_deg();
    if (!vehicle_.is_connected() || !vehicle_.is_holding() || !position || !yaw)
    {
        std::cerr << "Need Hold mode, recent local position, and yaw before movement\n";
        if (vehicle_.is_connected() && vehicle_.is_holding())
        {
            land_and_wait();
        }
        return false;
    }

    /*
     * Keep the current height and heading. NED targets are absolute local
     * coordinates, so add each offset to this captured hover position.
     * This is a one-metre square in local North/East axes, not body axes.
     */
    const LocalPosition origin = position.value();
    const LocalPosition targets[]
    {
        {origin.north_m + 1.0f, origin.east_m,        origin.down_m},
        {origin.north_m + 1.0f, origin.east_m + 1.0f, origin.down_m},
        {origin.north_m,        origin.east_m + 1.0f, origin.down_m},
        {origin.north_m,        origin.east_m,        origin.down_m}
    };

    /*
     * Seed the current position before starting Offboard. MAVSDK resends it.
     * Three host seconds allow over one simulated second at your 0.5 speed.
     */
    if (!vehicle_.set_position_target(origin, yaw.value()))
    {
        land_and_wait();
        return false;
    }
    sleep_for(seconds(3));
    if (!vehicle_.is_connected() || !vehicle_.is_holding() || !vehicle_.local_position())
    {
        if (vehicle_.is_connected() && vehicle_.is_holding())
        {
            land_and_wait();
        }
        return false;
    }
    if (!vehicle_.start_offboard())
    {
        if (vehicle_.is_connected() && vehicle_.is_holding())
        {
            land_and_wait();
        }
        return false;
    }

    const auto start_deadline = steady_clock::now() + seconds(10);
    while (vehicle_.is_connected() && vehicle_.is_holding()
           && steady_clock::now() < start_deadline)
    {
        sleep_for(milliseconds(200));
    }
    if (!vehicle_.is_connected() || !vehicle_.is_offboard())
    {
        std::cerr << "Offboard mode was not confirmed\n";
        return false;
    }

    int corner = 1;
    for (const LocalPosition& target : targets)
    {
        std::cout << "Square target " << corner++ << ": N=" << target.north_m
                  << ", E=" << target.east_m << ", D=" << target.down_m << '\n';
        if (!vehicle_.is_offboard()
            || !vehicle_.set_position_target(target, yaw.value())
            || !wait_for_position(target, origin))
        {
            return false;
        }
    }

    /* stop() requests Hold. Confirm the observed mode even if its ACK times out. */
    if (!vehicle_.is_connected() || !vehicle_.is_offboard())
    {
        return false;
    }
    vehicle_.stop_offboard();
    const auto stop_deadline = steady_clock::now() + seconds(10);
    while (vehicle_.is_connected() && vehicle_.is_offboard()
           && steady_clock::now() < stop_deadline)
    {
        sleep_for(milliseconds(200));
    }
    if (!vehicle_.is_connected() || !vehicle_.is_holding())
    {
        std::cerr << "Hold mode was not confirmed after the square\n";
        return false;
    }
    vehicle_.release_offboard();
    std::cout << "Square complete; returned to the starting hover position\n";
    return true;
}

bool Mission::wait_for_position(const LocalPosition& target, const LocalPosition& origin)
{
    const auto deadline = steady_clock::now() + seconds(30);
    int close_checks = 0;
    while (steady_clock::now() < deadline)
    {
        if (!vehicle_.is_connected() || !vehicle_.is_offboard()
            || !vehicle_.is_armed() || !vehicle_.is_in_air())
        {
            std::cerr << "Movement state changed; check PX4/QGroundControl\n";
            return false;
        }
        auto position = vehicle_.local_position();
        if (!position)
        {
            std::cerr << "Local position missing, invalid, or stale\n";
            return false;
        }

        const auto& current = position.value();
        if (std::hypot(current.north_m - origin.north_m,
                       current.east_m - origin.east_m) > 3.0f
            || std::abs(current.down_m - origin.down_m) > 0.75f)
        {
            std::cerr << "Exceeded the square test's software position limits\n";
            return false;
        }
        const float error = std::hypot(current.north_m - target.north_m,
                                       current.east_m - target.east_m,
                                       current.down_m - target.down_m);
        close_checks = error <= 0.15f ? close_checks + 1 : 0;
        if (close_checks >= 5)
        {
            std::cout << "Reached square target\n";
            return true;
        }
        sleep_for(milliseconds(200));
    }
    std::cerr << "Square target was not reached within 30 seconds\n";
    return false;
}

bool Mission::land_and_wait()
{
    if (!vehicle_.is_connected()
        || (!vehicle_.is_holding() && !vehicle_.is_taking_off()
            && !vehicle_.is_landing() && !vehicle_.is_offboard()))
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
        if (!vehicle_.is_landing() && !vehicle_.is_holding()
            && !vehicle_.is_taking_off() && !vehicle_.is_offboard())
        {
            std::cerr << "Flight mode changed during landing; leaving control with PX4/pilot\n";
            return false;
        }
        sleep_for(seconds(1));
    }

    std::cerr << "Landing/disarming was not confirmed within 90 seconds\n";
    return false;
}
