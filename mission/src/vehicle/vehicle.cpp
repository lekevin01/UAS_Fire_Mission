/**
 * @file vehicle.cpp
 * @brief MAVSDK adapter. All aircraft-facing SDK calls stay in this layer.
 */

#include "vehicle/vehicle.hpp"

#include <mavsdk/system.hpp>

#include <cmath>
#include <sstream>

namespace
{
    template<typename Result>
    CommandResult describe(const std::string& operation, Result value, Result success)
    {
        std::ostringstream text;
        text << operation << ": " << value;
        return CommandResult{value == success, text.str()};
    }

    FlightMode project_mode(mavsdk::Telemetry::FlightMode mode)
    {
        switch (mode)
        {
            case mavsdk::Telemetry::FlightMode::Unknown: return FlightMode::Unknown;
            case mavsdk::Telemetry::FlightMode::Offboard: return FlightMode::Offboard;
            case mavsdk::Telemetry::FlightMode::Hold: return FlightMode::Hold;
            case mavsdk::Telemetry::FlightMode::Land: return FlightMode::Land;
            default: return FlightMode::Other;
        }
    }
}

Vehicle::Vehicle()
{
    /* This affects SDK request timeouts, not PX4's onboard failsafe settings. */
    mavsdk_.set_timeout_s(2.0);
}

Vehicle::~Vehicle()
{
    unsubscribe_telemetry();
    release_offboard();
}

bool Vehicle::connect(const std::string& url, double timeout_s)
{
    if (connection_attempted_)
    {
        last_error_ = "Use a new Vehicle for a new connection attempt.";
        return false;
    }
    connection_attempted_ = true;
    if (url.empty() || !std::isfinite(timeout_s) || timeout_s <= 0.0 || timeout_s > 120.0)
    {
        last_error_ = "Invalid connection URL or discovery timeout.";
        return false;
    }

    const auto result = mavsdk_.add_any_connection(url);
    if (result != mavsdk::ConnectionResult::Success)
    {
        std::ostringstream text;
        text << "Connection failed: " << result;
        last_error_ = text.str();
        return false;
    }

    auto discovered = mavsdk_.first_autopilot(timeout_s);
    if (!discovered)
    {
        last_error_ = "Timed out waiting for an autopilot heartbeat.";
        return false;
    }
    system_ = discovered.value();
    action_ = std::make_unique<mavsdk::Action>(system_);
    telemetry_ = std::make_unique<mavsdk::Telemetry>(system_);
    offboard_ = std::make_unique<mavsdk::Offboard>(system_);
    return configure_telemetry();
}

const std::string& Vehicle::last_error() const
{
    return last_error_;
}

bool Vehicle::is_connected() const
{
    return system_ && system_->is_connected();
}

VehicleState Vehicle::state() const
{
    VehicleState copy;
    {
        std::lock_guard<std::mutex> lock(shared_state_->mutex);
        copy = shared_state_->latest;
    }
    copy.connected = is_connected();
    return copy;
}

std::optional<LocalPosition> Vehicle::local_position() const
{
    return state().position;
}

bool Vehicle::is_armable() const
{
    const auto sample = state();
    return sample.connected && sample.armable.value_or(false)
        && SteadyClock::now() - sample.health_received_at <= std::chrono::seconds(3);
}

bool Vehicle::configure_telemetry()
{
    auto storage = shared_state_;

    /*
     * Receive short callbacks into independently timestamped storage.
     * Invalid motion/attitude clears the corresponding optional immediately;
     * it must not refresh an old, apparently valid sample.
     */
    motion_subscription_ = telemetry_->subscribe_position_velocity_ned(
        [storage](mavsdk::Telemetry::PositionVelocityNed update)
        {
            const LocalPosition position
            {
                update.position.north_m, update.position.east_m, update.position.down_m
            };
            const LocalVelocity velocity
            {
                update.velocity.north_m_s, update.velocity.east_m_s, update.velocity.down_m_s
            };
            const bool valid_position = std::isfinite(position.north_m)
                && std::isfinite(position.east_m) && std::isfinite(position.down_m);
            const bool valid_velocity = std::isfinite(velocity.north_m_s)
                && std::isfinite(velocity.east_m_s) && std::isfinite(velocity.down_m_s);
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.position = valid_position ? std::optional<LocalPosition>(position) : std::nullopt;
            storage->latest.velocity = valid_velocity ? std::optional<LocalVelocity>(velocity) : std::nullopt;
            storage->latest.motion_received_at = SteadyClock::now();
        });

    attitude_subscription_ = telemetry_->subscribe_attitude_euler(
        [storage](mavsdk::Telemetry::EulerAngle update)
        {
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.yaw_deg = std::isfinite(update.yaw_deg)
                ? std::optional<float>(update.yaw_deg) : std::nullopt;
            storage->latest.attitude_received_at = SteadyClock::now();
        });

    health_subscription_ = telemetry_->subscribe_health(
        [storage](mavsdk::Telemetry::Health update)
        {
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.armable = update.is_armable;
            storage->latest.local_position_ok = update.is_local_position_ok;
            storage->latest.health_received_at = SteadyClock::now();
        });

    armed_subscription_ = telemetry_->subscribe_armed(
        [storage](bool armed)
        {
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.armed = armed;
            storage->latest.armed_received_at = SteadyClock::now();
        });

    in_air_subscription_ = telemetry_->subscribe_in_air(
        [storage](bool in_air)
        {
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.in_air = in_air;
            storage->latest.in_air_received_at = SteadyClock::now();
        });

    mode_subscription_ = telemetry_->subscribe_flight_mode(
        [storage](mavsdk::Telemetry::FlightMode mode)
        {
            std::lock_guard<std::mutex> lock(storage->mutex);
            storage->latest.flight_mode = project_mode(mode);
            storage->latest.mode_received_at = SteadyClock::now();
        });

    const auto motion_rate = telemetry_->set_rate_position_velocity_ned(10.0);
    const auto attitude_rate = telemetry_->set_rate_attitude_euler(10.0);
    if (motion_rate != mavsdk::Telemetry::Result::Success
        || attitude_rate != mavsdk::Telemetry::Result::Success)
    {
        std::ostringstream text;
        text << "Telemetry rates failed: motion=" << motion_rate << ", attitude=" << attitude_rate;
        last_error_ = text.str();
        unsubscribe_telemetry();
        return false;
    }
    last_error_.clear();
    return true;
}

void Vehicle::unsubscribe_telemetry()
{
    if (!telemetry_)
    {
        return;
    }
    if (motion_subscription_)
    {
        telemetry_->unsubscribe_position_velocity_ned(*motion_subscription_);
    }
    if (attitude_subscription_)
    {
        telemetry_->unsubscribe_attitude_euler(*attitude_subscription_);
    }
    if (health_subscription_)
    {
        telemetry_->unsubscribe_health(*health_subscription_);
    }
    if (armed_subscription_)
    {
        telemetry_->unsubscribe_armed(*armed_subscription_);
    }
    if (in_air_subscription_)
    {
        telemetry_->unsubscribe_in_air(*in_air_subscription_);
    }
    if (mode_subscription_)
    {
        telemetry_->unsubscribe_flight_mode(*mode_subscription_);
    }
    motion_subscription_.reset();
    attitude_subscription_.reset();
    health_subscription_.reset();
    armed_subscription_.reset();
    in_air_subscription_.reset();
    mode_subscription_.reset();
}

CommandResult Vehicle::set_local_target(const LocalTarget& target)
{
    if (!is_connected())
    {
        return CommandResult{false, "Aircraft disconnected."};
    }
    const auto& p = target.position;
    if (!std::isfinite(p.north_m) || !std::isfinite(p.east_m)
        || !std::isfinite(p.down_m) || !std::isfinite(target.yaw_deg))
    {
        return CommandResult{false, "Nonfinite target rejected."};
    }
    if (!offboard_)
    {
        offboard_ = std::make_unique<mavsdk::Offboard>(system_);
    }
    return describe("Local target", offboard_->set_position_ned(
        mavsdk::Offboard::PositionNedYaw{p.north_m, p.east_m, p.down_m, target.yaw_deg}),
        mavsdk::Offboard::Result::Success);
}

CommandResult Vehicle::start_offboard()
{
    if (!is_connected() || !offboard_)
    {
        return CommandResult{false, "Offboard is unavailable."};
    }
    return describe("Start Offboard", offboard_->start(), mavsdk::Offboard::Result::Success);
}

CommandResult Vehicle::stop_offboard()
{
    if (!is_connected() || !offboard_)
    {
        return CommandResult{false, "Offboard is unavailable."};
    }
    return describe("Stop Offboard / request Hold", offboard_->stop(), mavsdk::Offboard::Result::Success);
}

CommandResult Vehicle::arm()
{
    if (!is_connected() || !action_)
    {
        return CommandResult{false, "Action is unavailable."};
    }
    return describe("Arm", action_->arm(), mavsdk::Action::Result::Success);
}

CommandResult Vehicle::land()
{
    if (!is_connected() || !action_)
    {
        return CommandResult{false, "Action is unavailable."};
    }
    return describe("Land", action_->land(), mavsdk::Action::Result::Success);
}

void Vehicle::release_offboard()
{
    /* Unlike Offboard::stop(), local destruction requests no replacement mode. */
    offboard_.reset();
}
