/**
 * @file mission.hpp
 * @brief Basic PX4 SITL takeoff, hover, and landing lesson.
 * Reference: MAVSDK/cpp/examples/takeoff_and_land/takeoff_and_land.cpp
 */

#pragma once

class Vehicle;

class Mission
{
    public:
        /* Use the Vehicle created by main; this class does not own a copy. */
        explicit Mission(Vehicle& vehicle);

        /**
         * @brief Runs readiness, arm, takeoff, five-second hover, and landing.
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
        bool land_and_wait();

        Vehicle& vehicle_;
};
