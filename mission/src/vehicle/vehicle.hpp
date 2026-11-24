/**
 * @file vehicle.hpp
 * @brief PX4 vehicle interface built on MAVSDK.
 */

#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/offboard/offboard.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>

/**
 * Aircraft position relative to PX4's local origin.
 * All coordinates are in metres using North-East-Down axes.
 */
struct LocalPosition
{
    float north_m{};
    float east_m{};
    float down_m{};
};

class Vehicle
{
    public:
        /**
         * Construction initializes the connection infrastructure.
         * Destruction removes the position subscription.
         */
        Vehicle();
        ~Vehicle();

        /**
         * @brief Opens a connection, discovers an autopilot,
         *        and configures telemetry.
         * @param[in] url MAVSDK connection URL.
         * @return true if setup succeeded; false otherwise.
         */
        bool connect(const std::string& url);

        /**
         * @brief Returns a copy of the latest received local position.
         * @return Empty when missing, nonfinite, or older than three host seconds.
         * @note Recent telemetry alone does not establish estimator accuracy.
         */
        std::optional<LocalPosition> local_position() const;

        /**
         * @brief Checks whether the discovered aircraft is currently connected.
         * @return false before discovery or after the connection times out.
         */
        bool is_connected() const;

        /**
         * @brief Checks PX4's reported arming readiness.
         * @return false if disconnected, telemetry is unavailable,
         *         or PX4 does not report the aircraft as armable.
         */
        bool is_armable() const;

        /*
         * These read the Telemetry plugin's latest cached values, as in the
         * MAVSDK example. Connection checks belong in the mission's wait loops.
         */
        bool health_all_ok() const;
        bool is_armed() const;
        bool is_in_air() const;
        bool is_holding() const;
        bool is_taking_off() const;
        bool is_landing() const;
        bool is_offboard() const;
        std::optional<float> yaw_deg() const;

        /*
         * Each command checks MAVSDK's result and prints the reason on failure.
         * Success means request accepted; the mission observes completion.
         * takeoff() uses PX4's configured takeoff altitude.
         */
        bool hold();
        bool arm();
        bool takeoff();
        bool land();

        /* Local NED targets use metres; yaw uses degrees. SDK resends the target. */
        bool set_position_target(const LocalPosition& target, float yaw_deg);
        bool start_offboard();
        bool stop_offboard();
        void release_offboard();

    private:
        /**
         * @brief Requests the update rate and registers the callback.
         * @pre telemetry_ has been constructed.
         * @return true if configuration succeeded; false otherwise.
         */
        bool configure_telemetry();

        /**
         * Storage shared between the callback and position accessor.
         * The mutex protects the optional sample during reads and writes.
         */
        struct PositionState
        {
            std::mutex mutex;
            std::optional<LocalPosition> latest;
            std::chrono::steady_clock::time_point received_at;
        };

        /**
         * MAVSDK communication resources.
         * system_ retains the discovered aircraft representation.
         * action_ sends requests; telemetry_ receives aircraft state.
         * Declaration order keeps mavsdk_ alive until its plugins and
         * System pointer have been destroyed.
         */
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

        /**
         * Subscription management and shared position storage.
         * The handle identifies the registration used during cleanup.
         * The callback shares ownership of position_state_ so its data
         * remains alive while the callback uses it.
         */
        std::optional<mavsdk::Telemetry::PositionVelocityNedHandle> position_subscription_;

        std::shared_ptr<PositionState> position_state_
        {
            std::make_shared<PositionState>()
        };
};
