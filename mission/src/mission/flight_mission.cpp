/**
 * @file flight_mission.cpp
 * @brief Mission sequencing, completion checks, and bounded recovery.
 */

#include "mission/flight_mission.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace
{
    bool fresh(TimePoint received, TimePoint now, std::chrono::milliseconds limit)
    {
        return now >= received && now - received <= limit;
    }

    bool finite(const LocalPosition& value)
    {
        return std::isfinite(value.north_m) && std::isfinite(value.east_m)
            && std::isfinite(value.down_m);
    }

    bool finite(const LocalVelocity& value)
    {
        return std::isfinite(value.north_m_s) && std::isfinite(value.east_m_s)
            && std::isfinite(value.down_m_s);
    }

    float distance(const LocalPosition& a, const LocalPosition& b)
    {
        return std::hypot(std::hypot(a.north_m - b.north_m,
                                     a.east_m - b.east_m), a.down_m - b.down_m);
    }

    float speed(const LocalVelocity& value)
    {
        return std::hypot(std::hypot(value.north_m_s, value.east_m_s), value.down_m_s);
    }
}

MissionHooks make_wall_clock_hooks()
{
    return MissionHooks
    {
        []
        {
            return SteadyClock::now();
        },
        [](std::chrono::milliseconds duration)
        {
            std::this_thread::sleep_for(duration);
        },
        []
        {
            return false;
        },
        [](const std::string& text)
        {
            std::cout << text << std::endl;
        }
    };
}

std::string validate_config(const MissionConfig& config)
{
    if (!std::isfinite(config.height_m) || config.height_m < 0.5f
        || !std::isfinite(config.max_height_m) || config.max_height_m > 2.5f
        || config.height_m >= config.max_height_m)
    {
        return "Height must be at least 0.5 m and below the height limit (at most 2.5 m).";
    }

    if (!std::isfinite(config.hover_s) || config.hover_s < 0.0f || config.hover_s > 60.0f
        || !std::isfinite(config.max_radius_m) || config.max_radius_m <= 0.0f
        || config.max_radius_m > 10.0f
        || !std::isfinite(config.arrival_tolerance_m) || config.arrival_tolerance_m <= 0.0f
        || config.arrival_tolerance_m >= config.height_m
        || !std::isfinite(config.settle_speed_m_s) || config.settle_speed_m_s <= 0.0f)
    {
        return "Invalid hover time, flight envelope, arrival tolerance, or settling speed.";
    }

    const std::chrono::milliseconds waits[]
    {
        config.telemetry_max_age, config.ready_timeout, config.transition_timeout,
        config.travel_timeout, config.landing_timeout, config.settle_duration
    };
    for (auto wait : waits)
    {
        if (wait <= std::chrono::milliseconds::zero() || wait > std::chrono::minutes(15))
        {
            return "Timeouts must be positive and no longer than 15 minutes.";
        }
    }

    if (config.prestream_duration < std::chrono::seconds(1)
        || config.prestream_duration > std::chrono::seconds(30)
        || config.poll_interval < std::chrono::milliseconds(10)
        || config.poll_interval > std::chrono::milliseconds(500)
        || config.settle_duration >= config.travel_timeout)
    {
        return "Invalid prestream duration, polling interval, or settling duration.";
    }

    for (const auto& offset : config.route)
    {
        if (!std::isfinite(offset.north_m) || !std::isfinite(offset.east_m)
            || std::hypot(offset.north_m, offset.east_m)
                + config.arrival_tolerance_m >= config.max_radius_m)
        {
            return "Every route offset must be finite and inside the radius limit.";
        }
    }
    return {};
}

std::string local_readiness_problem(const VehicleState& state, TimePoint now,
                                    std::chrono::milliseconds max_age)
{
    if (!state.connected)
    {
        return "Aircraft disconnected.";
    }
    if (!state.position || !state.velocity || !finite(*state.position) || !finite(*state.velocity)
        || !fresh(state.motion_received_at, now, max_age))
    {
        return "Local position/velocity is missing, nonfinite, or stale.";
    }
    if (!state.yaw_deg || !std::isfinite(*state.yaw_deg)
        || !fresh(state.attitude_received_at, now, max_age))
    {
        return "Attitude is missing, nonfinite, or stale.";
    }
    if (!state.local_position_ok || !*state.local_position_ok
        || !state.armable || !fresh(state.health_received_at, now, max_age))
    {
        return "PX4 local-position health is unavailable, stale, or not ready.";
    }
    if (!state.armed || !state.in_air || !state.flight_mode
        || *state.flight_mode == FlightMode::Unknown
        || !fresh(state.armed_received_at, now, max_age)
        || !fresh(state.in_air_received_at, now, max_age)
        || !fresh(state.mode_received_at, now, max_age))
    {
        return "Armed, in-air, or flight-mode telemetry is missing, unknown, or stale.";
    }
    return {};
}

FlightMission::FlightMission(VehicleInterface& vehicle, MissionHooks hooks)
    : vehicle_(vehicle), hooks_(std::move(hooks))
{
    if (!hooks_.now || !hooks_.wait || !hooks_.cancelled || !hooks_.report)
    {
        throw std::invalid_argument("All mission hooks must be provided.");
    }
}

MissionPhase FlightMission::phase() const
{
    return phase_;
}

void FlightMission::enter(MissionPhase phase, const std::string& message)
{
    phase_ = phase;
    hooks_.report(message);
}

bool FlightMission::fail(Failure failure, const std::string& message)
{
    failure_ = failure;
    error_ = message;
    return false;
}

bool FlightMission::command(const CommandResult& result, const std::string& operation)
{
    if (!result.success)
    {
        return fail(Failure::Command, operation + ": " + result.message);
    }
    return true;
}

bool FlightMission::wait_for_ready()
{
    enter(MissionPhase::WaitingForState, "Waiting for fresh local-navigation state (no GPS check).");
    const auto deadline = hooks_.now() + config_.ready_timeout;
    std::string problem;

    while (hooks_.now() < deadline)
    {
        if (hooks_.cancelled())
        {
            return fail(Failure::Cancelled, "Cancelled before arming.");
        }
        const auto state = vehicle_.state();
        if (state.armed.value_or(false) || state.in_air.value_or(false))
        {
            return fail(Failure::ControlChanged, "Refusing to start on an already armed/airborne aircraft.");
        }

        problem = local_readiness_problem(state, hooks_.now(), config_.telemetry_max_age);
        if (problem.empty())
        {
            origin_ = *state.position;
            hover_target_ = LocalTarget
            {
                LocalPosition{origin_.north_m, origin_.east_m, origin_.down_m - config_.height_m},
                *state.yaw_deg
            };
            return true;
        }
        hooks_.wait(config_.poll_interval);
    }
    return fail(Failure::Timeout, "Readiness timed out: " + problem);
}

bool FlightMission::prepare_offboard()
{
    enter(MissionPhase::PreparingOffboard, "Priming Offboard with the current ground position.");
    if (!command(vehicle_.set_local_target(LocalTarget{origin_, hover_target_.yaw_deg}),
                 "Set initial position"))
    {
        return false;
    }

    const auto warmup_end = hooks_.now() + config_.prestream_duration;
    while (hooks_.now() < warmup_end)
    {
        if (hooks_.cancelled())
        {
            return fail(Failure::Cancelled, "Cancelled during Offboard preparation.");
        }
        const auto state = vehicle_.state();
        const auto problem = local_readiness_problem(state, hooks_.now(), config_.telemetry_max_age);
        if (!problem.empty())
        {
            return fail(Failure::Telemetry, problem);
        }
        if (*state.armed || *state.in_air)
        {
            return fail(Failure::ControlChanged, "Aircraft was armed outside this mission.");
        }
        hooks_.wait(config_.poll_interval);
    }

    offboard_requested_ = true;
    if (!command(vehicle_.start_offboard(), "Start Offboard"))
    {
        return false;
    }
    const auto deadline = hooks_.now() + config_.transition_timeout;
    while (hooks_.now() < deadline)
    {
        if (hooks_.cancelled())
        {
            return fail(Failure::Cancelled, "Cancelled before arming.");
        }
        const auto state = vehicle_.state();
        const auto problem = local_readiness_problem(state, hooks_.now(), config_.telemetry_max_age);
        if (!problem.empty())
        {
            return fail(Failure::Telemetry, problem);
        }
        if (*state.armed || *state.in_air)
        {
            return fail(Failure::ControlChanged, "Aircraft was armed outside this mission.");
        }
        if (*state.flight_mode == FlightMode::Offboard && *state.armable)
        {
            return true;
        }
        hooks_.wait(config_.poll_interval);
    }
    return fail(Failure::Timeout, "Offboard mode/arming readiness was not confirmed.");
}

bool FlightMission::arm_and_confirm()
{
    enter(MissionPhase::Arming, "Requesting normal arming; PX4 prearm checks remain enabled.");
    if (hooks_.cancelled())
    {
        return fail(Failure::Cancelled, "Cancelled before arming.");
    }

    const auto before_arm = vehicle_.state();
    const auto problem = local_readiness_problem(before_arm, hooks_.now(), config_.telemetry_max_age);
    if (!problem.empty())
    {
        return fail(Failure::Telemetry, problem);
    }
    if (*before_arm.flight_mode != FlightMode::Offboard || *before_arm.armed || *before_arm.in_air)
    {
        return fail(Failure::ControlChanged, "Aircraft state changed before arming.");
    }
    if (!*before_arm.armable || distance(*before_arm.position, origin_) > 0.25f)
    {
        return fail(Failure::Telemetry, "Arming readiness or initial local frame changed before arming.");
    }

    /* Record the attempt before sending: an ACK timeout does not prove rejection. */
    arm_requested_ = true;
    if (!command(vehicle_.arm(), "Arm"))
    {
        return false;
    }

    const auto deadline = hooks_.now() + config_.transition_timeout;
    while (hooks_.now() < deadline)
    {
        if (hooks_.cancelled())
        {
            return fail(Failure::Cancelled, "Cancelled while arming.");
        }
        const auto state = vehicle_.state();
        const auto problem = local_readiness_problem(state, hooks_.now(), config_.telemetry_max_age);
        if (!problem.empty())
        {
            return fail(Failure::Telemetry, problem);
        }
        if (*state.flight_mode != FlightMode::Offboard)
        {
            return fail(Failure::ControlChanged, "Flight mode changed while arming; relinquishing control.");
        }
        if (*state.armed)
        {
            return true;
        }
        hooks_.wait(config_.poll_interval);
    }
    return fail(Failure::Timeout, "Arming was not confirmed by telemetry.");
}

bool FlightMission::guard_flight(VehicleState* checked_state)
{
    if (hooks_.cancelled())
    {
        return fail(Failure::Cancelled, "Mission cancelled.");
    }
    const auto state = vehicle_.state();
    const auto now = hooks_.now();
    if (!state.connected)
    {
        return fail(Failure::Disconnected, "Aircraft connection lost.");
    }
    if (state.flight_mode && fresh(state.mode_received_at, now, config_.telemetry_max_age)
        && *state.flight_mode != FlightMode::Offboard)
    {
        return fail(Failure::ControlChanged, "PX4 left Offboard; relinquishing control without changing its mode.");
    }

    const auto problem = local_readiness_problem(state, now, config_.telemetry_max_age);
    if (!problem.empty())
    {
        return fail(Failure::Telemetry, problem);
    }
    if (!*state.armed)
    {
        return fail(Failure::Command, "Aircraft unexpectedly disarmed.");
    }

    const float radius = std::hypot(state.position->north_m - origin_.north_m,
                                    state.position->east_m - origin_.east_m);
    const float height = origin_.down_m - state.position->down_m;
    if (radius > config_.max_radius_m || height > config_.max_height_m || height < -0.5f)
    {
        return fail(Failure::Envelope, "Position exceeded the local mission envelope or the estimator frame changed.");
    }
    if (checked_state)
    {
        *checked_state = state;
    }
    return true;
}

bool FlightMission::move_and_settle(const LocalTarget& target)
{
    if (!guard_flight() || !command(vehicle_.set_local_target(target), "Set local target"))
    {
        return false;
    }
    const auto deadline = hooks_.now() + config_.travel_timeout;
    std::optional<TimePoint> settled_since;

    while (hooks_.now() < deadline)
    {
        VehicleState state;
        if (!guard_flight(&state))
        {
            return false;
        }
        const bool arrived = *state.in_air
            && distance(*state.position, target.position) <= config_.arrival_tolerance_m
            && speed(*state.velocity) <= config_.settle_speed_m_s;

        if (arrived)
        {
            if (!settled_since)
            {
                settled_since = hooks_.now();
            }
            if (hooks_.now() - *settled_since >= config_.settle_duration)
            {
                return true;
            }
        }
        else
        {
            settled_since.reset();
        }
        hooks_.wait(config_.poll_interval);
    }
    return fail(Failure::Timeout, "Target arrival/settling timed out.");
}

bool FlightMission::hold_position()
{
    enter(MissionPhase::Hovering, "Hovering at the confirmed local target.");
    const auto deadline = hooks_.now()
        + std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<float>(config_.hover_s));
    while (hooks_.now() < deadline)
    {
        if (!guard_flight())
        {
            return false;
        }
        hooks_.wait(config_.poll_interval);
    }
    return guard_flight();
}

bool FlightMission::land_and_confirm(bool send_request)
{
    enter(MissionPhase::Landing, "Waiting for landing and automatic disarming.");
    const auto requested_at = hooks_.now();
    const auto before_land = vehicle_.state();
    if (!before_land.connected)
    {
        return fail(Failure::Disconnected, "Connection lost before landing request.");
    }
    if (!before_land.flight_mode
        || !fresh(before_land.mode_received_at, requested_at, config_.telemetry_max_age))
    {
        return fail(Failure::Telemetry, "Flight mode unavailable before landing request.");
    }
    if (*before_land.flight_mode != FlightMode::Offboard && *before_land.flight_mode != FlightMode::Land)
    {
        return fail(Failure::ControlChanged, "Flight mode changed before landing request; relinquishing control.");
    }
    if (send_request && !command(vehicle_.land(), "Land"))
    {
        return false;
    }
    const auto deadline = hooks_.now() + config_.landing_timeout;

    /* Landing can continue without valid local position; monitor mode and flags. */
    while (hooks_.now() < deadline)
    {
        const auto state = vehicle_.state();
        const auto now = hooks_.now();
        if (!state.connected)
        {
            return fail(Failure::Disconnected, "Connection lost during landing; landing cannot be confirmed.");
        }
        if (!state.flight_mode || !fresh(state.mode_received_at, now, config_.telemetry_max_age))
        {
            return fail(Failure::Telemetry, "Flight mode became unavailable during landing.");
        }
        if (*state.flight_mode != FlightMode::Land && *state.flight_mode != FlightMode::Offboard)
        {
            return fail(Failure::ControlChanged, "Flight mode changed during landing; relinquishing control.");
        }

        const bool current_flags = state.armed && state.in_air
            && state.armed_received_at >= requested_at && state.in_air_received_at >= requested_at
            && fresh(state.armed_received_at, now, config_.telemetry_max_age)
            && fresh(state.in_air_received_at, now, config_.telemetry_max_age);
        if (current_flags && !*state.armed && !*state.in_air)
        {
            return true;
        }
        if (now - requested_at > config_.transition_timeout && *state.flight_mode != FlightMode::Land)
        {
            return fail(Failure::Timeout, "Landing mode was not confirmed.");
        }
        hooks_.wait(config_.poll_interval);
    }
    return fail(Failure::Timeout, "Landing/disarming was not confirmed before the deadline. No forced disarm was sent.");
}

MissionResult FlightMission::recover()
{
    const std::string original_error = error_;
    const Failure original_failure = failure_;
    bool landed = false;
    const auto state = vehicle_.state();
    const bool mode_known = state.flight_mode
        && fresh(state.mode_received_at, hooks_.now(), config_.telemetry_max_age);

    /* Never counteract a mode takeover, and never claim recovery on a lost link. */
    if (arm_requested_ && state.connected && mode_known && original_failure != Failure::ControlChanged
        && (*state.flight_mode == FlightMode::Offboard || *state.flight_mode == FlightMode::Land))
    {
        hooks_.report("Mission stopped: " + original_error + " Attempting/monitoring landing.");
        landed = land_and_confirm(*state.flight_mode != FlightMode::Land);
    }
    else if (!arm_requested_ && offboard_requested_ && state.connected && mode_known
             && *state.flight_mode == FlightMode::Offboard
             && state.armed && !*state.armed && state.in_air && !*state.in_air
             && fresh(state.armed_received_at, hooks_.now(), config_.telemetry_max_age)
             && fresh(state.in_air_received_at, hooks_.now(), config_.telemetry_max_age))
    {
        const auto stopped = vehicle_.stop_offboard();
        if (!stopped.success)
        {
            hooks_.report("Disarmed Offboard cleanup: " + stopped.message);
        }
    }

    vehicle_.release_offboard();
    std::string message = original_error;
    if (arm_requested_)
    {
        message += landed ? " Landing and disarming confirmed." : " Landing/disarming NOT confirmed; inspect PX4/QGC.";
    }
    enter(MissionPhase::Aborted, message);
    return MissionResult{false, landed, message};
}

MissionResult FlightMission::run(const MissionConfig& config)
{
    config_ = config;
    failure_ = Failure::None;
    error_.clear();
    offboard_requested_ = false;
    arm_requested_ = false;
    const auto invalid = validate_config(config_);
    if (!invalid.empty())
    {
        enter(MissionPhase::Aborted, invalid);
        return MissionResult{false, false, invalid};
    }

    try
    {
        if (!wait_for_ready() || !prepare_offboard() || !arm_and_confirm())
        {
            return recover();
        }
        enter(MissionPhase::Ascending, "Ascending using a local NED position target.");
        if (!move_and_settle(hover_target_) || !hold_position())
        {
            return recover();
        }

        for (const auto& offset : config_.route)
        {
            enter(MissionPhase::FollowingRoute, "Following the next local route offset.");
            LocalTarget target = hover_target_;
            target.position.north_m += offset.north_m;
            target.position.east_m += offset.east_m;
            if (!move_and_settle(target))
            {
                return recover();
            }
        }
        if (!config_.route.empty())
        {
            enter(MissionPhase::Returning, "Returning to the launch North/East position at hover height.");
            if (!move_and_settle(hover_target_))
            {
                return recover();
            }
        }
        if (!guard_flight() || !land_and_confirm())
        {
            return recover();
        }
        vehicle_.release_offboard();
        enter(MissionPhase::Completed, "Mission completed; landing and disarming confirmed.");
        return MissionResult{true, true, "Mission completed; landing and disarming confirmed."};
    }
    catch (const std::exception& error)
    {
        fail(Failure::Command, std::string("Mission exception: ") + error.what());
        return recover();
    }
}
