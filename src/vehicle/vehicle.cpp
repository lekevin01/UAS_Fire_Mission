/**
 * @file vehicle.cpp
 * @brief Implements the PX4 vehicle interface.
 */

#include "vehicle/vehicle.hpp"
#include <mavsdk/system.hpp>

#include <iostream>

Vehicle::Vehicle()
{
}

Vehicle::~Vehicle()
{
    /*
     * Setup may have failed before registration. Unsubscribe only when
     * both the Telemetry plugin and a stored handle are available.
     */
    if (telemetry_ && position_subscription_.has_value())
    {
        telemetry_->unsubscribe_position_velocity_ned(
            position_subscription_.value());
    }
}

bool Vehicle::connect(const std::string& url)
{
    /*
     * Opening the communication connection and discovering the aircraft
     * are separate steps. Plugins are created after discovery succeeds.
     */
    mavsdk::ConnectionResult connection_result =
        mavsdk_.add_any_connection(url);

    if (connection_result != mavsdk::ConnectionResult::Success)
    {
        std::cerr << "Connection failed: "
                  << connection_result << '\n';
        return false;
    }

    auto system = mavsdk_.first_autopilot(3.0);

    if (!system)
    {
        std::cerr << "Timed out waiting for system\n";
        return false;
    }

    system_ = system.value();
    action_ = std::make_unique<mavsdk::Action>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);

    if (!configure_telemetry())
    {
        return false;
    }

    return true;
}

bool Vehicle::is_connected() const
{
    /*
     * No System pointer exists until discovery succeeds.
     * Once available, ask MAVSDK whether its heartbeat connection
     * is still active.
     */
    if (!system_)
    {
        return false;
    }

    return system_->is_connected();
}

bool Vehicle::is_armable() const
{
    /*
     * Require an active connection and a Telemetry plugin before
     * reading PX4's reported health.
     */
    if (!is_connected() || !telemetry_)
    {
        return false;
    }

    mavsdk::Telemetry::Health health = telemetry_->health();

    return health.is_armable;
}

bool Vehicle::configure_telemetry()
{
    /*
     * Request local position and velocity updates at 1 Hz.
     * A successful rate request does not establish estimator validity.
     */
    mavsdk::Telemetry::Result rate_result =
        telemetry_->set_rate_position_velocity_ned(1.0);

    if (rate_result != mavsdk::Telemetry::Result::Success)
    {
        std::cerr << "Setting local position update rate failed: "
                  << rate_result << '\n';
        return false;
    }

    /*
     * Capture shared storage rather than Vehicle itself.
     * Each callback converts the received position and replaces the
     * stored sample while holding the mutex. The lock is released
     * automatically when the callback body ends.
     */
    auto state = position_state_;

    auto on_position = [state](mavsdk::Telemetry::PositionVelocityNed update)
    {
        LocalPosition position
        {
            update.position.north_m,
            update.position.east_m,
            update.position.down_m
        };

        std::lock_guard<std::mutex> lock(state->mutex);
        state->latest = position;
    };

    position_subscription_ =
        telemetry_->subscribe_position_velocity_ned(on_position);

    return true;
}

std::optional<LocalPosition> Vehicle::local_position() const
{
    /*
     * Return a protected copy so the caller can examine the sample
     * after the lock has been released.
     */
    std::lock_guard<std::mutex> lock(position_state_->mutex);
    return position_state_->latest;
}