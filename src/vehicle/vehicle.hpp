/**
 * @file    vehicle.hpp
 * @brief   PX4 vehicle interface built on MAVSDK.
 * @version 0.1
 * @date    2026-10-31
 * @details Wraps the MAVSDK connection and the Action and Telemetry plugins so
 *          the mission layer never calls MAVSDK directly.
 */


#pragma once 


#include <string>
#include <mavsdk/mavsdk.hpp>

class Vehicle
{
    public:
        Vehicle();

        bool connect(const std::string& url);

    private:
        mavsdk::Mavsdk mavsdk_ 
        { 
            mavsdk::Mavsdk::Configuration 
            {
                mavsdk::ComponentType::CompanionComputer
            }
        };
                            
};

