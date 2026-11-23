/**
 * @file vehicle_interface.hpp
 * @brief Project types and aircraft operations; no MAVSDK dependency.
 */

#pragma once

#include <chrono>
#include <optional>
#include <string>

using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;

/** Local estimator coordinates in metres; Down is positive downward. */
struct LocalPosition
{
    float north_m{};
    float east_m{};
    float down_m{};
};

struct LocalVelocity
{
    float north_m_s{};
    float east_m_s{};
    float down_m_s{};
};

enum class FlightMode
{
    Unknown,
    Offboard,
    Hold,
    Land,
    Other
};

/**
 * Snapshot of independently timestamped telemetry streams.
 * Empty values mean missing or invalid data. Timestamps record host receipt,
 * not sensor capture time. They detect a stalled stream, not transport delay.
 * Health may reject local navigation without rejecting all aircraft operation.
 */
struct VehicleState
{
    bool connected{};
    std::optional<LocalPosition> position;
    std::optional<LocalVelocity> velocity;
    std::optional<float> yaw_deg;
    std::optional<bool> armable;
    std::optional<bool> local_position_ok;
    std::optional<bool> armed;
    std::optional<bool> in_air;
    std::optional<FlightMode> flight_mode;

    TimePoint motion_received_at{};
    TimePoint attitude_received_at{};
    TimePoint health_received_at{};
    TimePoint armed_received_at{};
    TimePoint in_air_received_at{};
    TimePoint mode_received_at{};
};

/** A local position command, including yaw in degrees in the local NED frame. */
struct LocalTarget
{
    LocalPosition position;
    float yaw_deg{};
};

/** Acceptance of a request is separate from telemetry-confirmed completion. */
struct CommandResult
{
    bool success{};
    std::string message;
};

/**
 * Mission-facing contract. Concrete Vehicle owns MAVSDK; tests use a fake.
 * Calls are made from one mission thread. state() can run alongside callbacks.
 */
class VehicleInterface
{
    public:
        virtual ~VehicleInterface() = default;
        virtual VehicleState state() const = 0;
        virtual CommandResult set_local_target(const LocalTarget& target) = 0;
        virtual CommandResult start_offboard() = 0;
        virtual CommandResult stop_offboard() = 0;
        virtual CommandResult arm() = 0;
        virtual CommandResult land() = 0;

        /** Drop the Offboard plugin without requesting another flight mode. */
        virtual void release_offboard() = 0;
};
