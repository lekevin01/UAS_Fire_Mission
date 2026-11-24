/**
 * @file mission.hpp
 * @brief PX4 SITL takeoff, local square movement, and landing test.
 * Reference: MAVSDK/cpp/examples/takeoff_and_land/takeoff_and_land.cpp
 */

#pragma once

class Vehicle;
struct LocalPosition;

class Mission
{
    public:
        /* Use the Vehicle created by main; this class does not own a copy. */
        explicit Mission(Vehicle& vehicle);

        /**
         * @brief Runs takeoff, hover, a one-metre square, and landing in SITL.
         * @return true only after landing and automatic disarming are observed.
         * @note SITL lesson using PX4's configured takeoff altitude. This is not
         *       the indoor/GPS-denied controller. Abrupt process termination
         *       does not run a landing routine.
         */
        bool run();

    private:
        bool wait_until_ready();
        bool wait_for_takeoff();
        bool hover();
        bool fly_square();
        bool wait_for_position(const LocalPosition& target, const LocalPosition& origin);
        bool land_and_wait();

        Vehicle& vehicle_;
};
