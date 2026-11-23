/**
 * @file vehicle.hpp
 * @brief Owns MAVSDK and translates it into the project vehicle interface.
 */

#pragma once

#include "vehicle/vehicle_interface.hpp"

#include <memory>
#include <mutex>

#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/offboard/offboard.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>

class Vehicle final : public VehicleInterface
{
    public:
        Vehicle();
        ~Vehicle() override;

        /**
         * @brief Opens one MAVLink connection and registers telemetry.
         * @param[in] url MAVSDK connection URL, e.g. udpin://0.0.0.0:14540.
         * @param[in] timeout_s Discovery timeout in host seconds.
         * @note Make one connection attempt per Vehicle instance.
         */
        bool connect(const std::string& url, double timeout_s = 10.0);
        const std::string& last_error() const;

        /**
         * Read-only project state. A snapshot is a protected copy; its individual
         * streams were received at different times. Mission code checks their age.
         * local_position() and is_armable() preserve the previous teaching API.
         */
        VehicleState state() const override;
        std::optional<LocalPosition> local_position() const;
        bool is_connected() const;
        bool is_armable() const;

        /**
         * Command results describe request acceptance, not arrival/completion.
         * Only the mission thread calls these methods. No force-arm or airborne
         * disarm is provided. Flight mode changes remain observable in state().
         */
        CommandResult set_local_target(const LocalTarget& target) override;
        CommandResult start_offboard() override;
        CommandResult stop_offboard() override;
        CommandResult arm() override;
        CommandResult land() override;
        void release_offboard() override;

    private:
        bool configure_telemetry();
        void unsubscribe_telemetry();

        /**
         * Callbacks capture shared storage instead of this. A queued callback
         * may finish after unsubscription without accessing a destroyed Vehicle.
         */
        struct SharedState
        {
            std::mutex mutex;
            VehicleState latest;
        };

        /** Plugins/System are destroyed before their owning MAVSDK instance. */
        mavsdk::Mavsdk mavsdk_
        {
            mavsdk::Mavsdk::Configuration
            {
                mavsdk::ComponentType::CompanionComputer
            }
        };

        std::shared_ptr<mavsdk::System> system_;
        std::unique_ptr<mavsdk::Action> action_;
        std::unique_ptr<mavsdk::Telemetry> telemetry_;
        std::unique_ptr<mavsdk::Offboard> offboard_;

        /** One independently removable registration per telemetry stream. */
        std::optional<mavsdk::Telemetry::PositionVelocityNedHandle> motion_subscription_;
        std::optional<mavsdk::Telemetry::AttitudeEulerHandle> attitude_subscription_;
        std::optional<mavsdk::Telemetry::HealthHandle> health_subscription_;
        std::optional<mavsdk::Telemetry::ArmedHandle> armed_subscription_;
        std::optional<mavsdk::Telemetry::InAirHandle> in_air_subscription_;
        std::optional<mavsdk::Telemetry::FlightModeHandle> mode_subscription_;

        std::shared_ptr<SharedState> shared_state_{std::make_shared<SharedState>()};
        bool connection_attempted_{};
        std::string last_error_;
};
