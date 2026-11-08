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
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>
#include <system.hpp>
#include <memory>

class Vehicle
{
    public:
        Vehicle();


        /**
         * @brief Opens a MAVLink connection and waits for an autopilot.
         *
         * @param[in] url MAVSDK connection URL, such as
         *                "udpin://0.0.0.0:14540" for PX4 SITL.
         *
         * @retval true The connection opened and an autopilot was discovered.
         * @retval false Connection opening, autopilot discovery, or telemetry
         *               configuration failed.
         */
        bool connect(const std::string& url);


    private:

        /**
         * @brief Configures telemetry updates needed by the mission.
         * @pre telemetry_ has been constructed.
         * @return true if configuration succeeded; false otherwise.
         */
            bool configure_telemetry();



        mavsdk::Mavsdk mavsdk_ 
        { 
            mavsdk::Mavsdk::Configuration 
            {
                mavsdk::ComponentType::CompanionComputer
            }
        };

        std::shared_ptr<mavsdk::System> system_;        /* Shared pointer to the discovered System */
        std::unique_ptr<mavsdk::Action> action_;
        std::unique_ptr<mavsdk::Telemetry> telemetry_;  /* Owns the plugin used to read this aircraft's telemetry*/

                            
};

