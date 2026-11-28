/**
 * @file mission.cpp
 * @brief Executes local SITL routes with waypoint pause/resume and confirmed landing.
 *
 * The timer keeps Offboard messages flowing while telemetry confirms progress.
 * Durations use wall-clock time, including when PX4 runs at half speed.
 * @see https://docs.px4.io/main/en/ros2/offboard_control
 */

#include <algorithm>
#include <cmath>

#include "uas_fire_mission/mission.hpp"
#include "uas_fire_mission/vehicle.hpp"

Mission::Mission(Vehicle& vehicle, const Config& config, Clock::time_point now)
    : vehicle_(vehicle), config_(config), phase_started_(now), last_wait_log_(now)
{
    std::string problem;
    if (!configure_route(problem))
    {
        fail(problem.c_str());
        return;
    }

    RCLCPP_INFO(vehicle_.get_logger(), "SITL route=%s, altitude=%.2f m, waypoints=%zu",
        config_.route.c_str(), config_.altitude_m, waypoints_.size());
    RCLCPP_INFO(vehicle_.get_logger(),
        "SITL mission: waiting for telemetry and preflight checks. Keep QGroundControl connected.");
}

bool Mission::configure_route(std::string& problem)
{
    /* Validate settings used by the selected route before any flight request. */
    if (!std::isfinite(config_.altitude_m) || config_.altitude_m < 0.5 || config_.altitude_m > 1.5)
    {
        problem = "altitude_m must be between 0.5 and 1.5 for this SITL mission.";
        return false;
    }
    if (!std::isfinite(config_.max_radius_m) || config_.max_radius_m < 1.0 || config_.max_radius_m > 10.0)
    {
        problem = "max_radius_m must be between 1 and 10 metres.";
        return false;
    }
    if (!std::isfinite(config_.hover_s) || config_.hover_s < 0.0 || config_.hover_s > 60.0 ||
        !std::isfinite(config_.waypoint_hold_s) || config_.waypoint_hold_s < 0.0 ||
        config_.waypoint_hold_s > 30.0)
    {
        problem = "hover_s must be 0..60 and waypoint_hold_s must be 0..30 seconds.";
        return false;
    }

    /* Leave a 0.25 m planning margin inside the measured horizontal abort radius. */
    const double plan_radius = config_.max_radius_m - 0.25;
    if (config_.route == "north_return" || config_.route == "square")
    {
        if (!std::isfinite(config_.leg_m) || config_.leg_m < 0.25 || config_.leg_m > plan_radius)
        {
            problem = "leg_m must be at least 0.25 and fit inside max_radius_m minus 0.25.";
            return false;
        }
        const float leg = static_cast<float>(config_.leg_m);
        const double hold = config_.waypoint_hold_s;
        /* Each row is {North offset, East offset, hold seconds}. */
        if (config_.route == "square")
        {
            waypoints_ = {{leg, 0.0F, hold}, {leg, leg, hold},
                {0.0F, leg, hold}, {0.0F, 0.0F, 0.0}};
        }
        else
        {
            waypoints_ = {{leg, 0.0F, hold}, {0.0F, 0.0F, 0.0}};
        }
    }
    else if (config_.route == "search")
    {
        if (!std::isfinite(config_.search_length_m) || !std::isfinite(config_.search_width_m) ||
            config_.search_length_m < 0.25 || config_.search_width_m < 0.25 ||
            config_.search_length_m > plan_radius || config_.search_width_m > plan_radius)
        {
            problem = "Search dimensions must be at least 0.25 m and fit inside the planning radius.";
            return false;
        }
        if (!std::isfinite(config_.lane_spacing_m) || config_.lane_spacing_m < 0.1 ||
            config_.lane_spacing_m > config_.search_width_m)
        {
            problem = "lane_spacing_m must be at least 0.1 and no greater than search_width_m.";
            return false;
        }
        if (std::ceil(config_.search_width_m / config_.lane_spacing_m - 0.000001) > 49.0)
        {
            problem = "The search would exceed 100 waypoints. Increase lane_spacing_m.";
            return false;
        }
        make_search_waypoints();
    }
    else if (config_.route != "hover")
    {
        problem = "Unknown route. Choose hover, north_return, square, or search.";
        return false;
    }

    for (const auto& waypoint : waypoints_)
    {
        if (std::hypot(waypoint.north, waypoint.east) > plan_radius)
        {
            problem = "A waypoint exceeds the planning radius. Reduce the route size or increase max_radius_m.";
            return false;
        }
    }
    return true;
}

void Mission::make_search_waypoints()
{
    /* Alternate North/South passes, shifting East between lanes, then return to the start. */
    const auto steps = static_cast<std::size_t>(
        std::ceil(config_.search_width_m / config_.lane_spacing_m - 0.000001));
    float previous_north = 0.0F;
    for (std::size_t lane = 0; lane <= steps; ++lane)
    {
        const float east = static_cast<float>(lane == steps ? config_.search_width_m :
            std::min(config_.search_width_m, lane * config_.lane_spacing_m));
        const float north = lane % 2 == 0 ? static_cast<float>(config_.search_length_m) : 0.0F;
        if (lane != 0)
        {
            waypoints_.push_back({previous_north, east, 0.0});
        }
        waypoints_.push_back({north, east, config_.waypoint_hold_s});
        previous_north = north;
    }
    waypoints_.push_back({0.0F, 0.0F, 0.0});
}

void Mission::update(Clock::time_point now)
{
    if (finished())
    {
        return;
    }

    const double elapsed = std::chrono::duration<double>(now - phase_started_).count();
    if (phase_ == Phase::Waiting)
    {
        wait_for_vehicle(now, elapsed);
        return;
    }

    /* Stop issuing external commands if fresh flight-state feedback is lost. */
    if (!vehicle_.flight_state_fresh() || vehicle_.failsafe())
    {
        fail("PX4 state is stale or a failsafe is active. External control stopped; use QGC.");
        return;
    }
    if (phase_ == Phase::Landing)
    {
        update_landing(now, elapsed);
        return;
    }

    const bool control_confirmed = phase_ == Phase::Arming ||
        phase_ == Phase::Takeoff || phase_ == Phase::Hover ||
        phase_ == Phase::Travel || phase_ == Phase::HoldWaypoint || phase_ == Phase::Paused;
    if (control_confirmed && !vehicle_.offboard())
    {
        fail("PX4 left Offboard mode. External control stopped without overriding the new mode.");
        return;
    }
    if (!vehicle_.position_ready() || frame_changed())
    {
        if (vehicle_.armed() && vehicle_.offboard())
        {
            begin_landing(now, true);
        }
        else
        {
            fail("Local position became invalid or its reference frame changed.");
        }
        return;
    }

    /* A 100 ms timer publishes at 10 Hz, above PX4's required Offboard rate. */
    vehicle_.hold_position(target_north_, target_east_, target_down_, yaw_);
    switch (phase_)
    {
        case Phase::Preparing:
            prepare_control(now, elapsed);
            break;
        case Phase::Offboard:
            confirm_offboard(now, elapsed);
            break;
        case Phase::Arming:
            confirm_arming(now, elapsed);
            break;
        case Phase::Takeoff:
        case Phase::Hover:
        case Phase::Travel:
        case Phase::HoldWaypoint:
        case Phase::Paused:
            fly(now, elapsed);
            break;
        default:
            break;
    }
}

bool Mission::set_paused(bool paused, Clock::time_point now)
{
    /* Only interrupt horizontal waypoint flight, never takeoff or landing. */
    if (phase_ != Phase::Travel && phase_ != Phase::HoldWaypoint && phase_ != Phase::Paused)
    {
        return false;
    }
    if (!vehicle_.flight_state_fresh() || !vehicle_.position_ready() || vehicle_.failsafe() ||
        !vehicle_.armed() || !vehicle_.offboard() || frame_changed())
    {
        return false;
    }
    if (phase_ == Phase::Paused && now - phase_started_ >= std::chrono::seconds(30))
    {
        return false; /* Do not let a late service request bypass the pause timeout. */
    }

    if (paused && phase_ != Phase::Paused)
    {
        /* Hold the measured horizontal position while retaining route altitude and heading. */
        const auto& position = vehicle_.position();
        target_north_ = position.x;
        target_east_ = position.y;
        enter(Phase::Paused, now, "Route paused. Holding position; resume within 30 seconds.");
    }
    else if (!paused && phase_ == Phase::Paused)
    {
        /* Keep the waypoint index. Approach it again and restart its normal hold. */
        select_waypoint(now);
    }
    return true;
}

void Mission::wait_for_vehicle(Clock::time_point now, double elapsed)
{
    if (vehicle_.flight_state_fresh() && vehicle_.armed())
    {
        fail("Aircraft is already armed; this mission will not take control.");
    }
    else if (vehicle_.flight_state_fresh() && vehicle_.position_ready() && vehicle_.landed())
    {
        const auto& position = vehicle_.position();
        north_ = position.x;
        east_ = position.y;
        target_north_ = north_;
        target_east_ = east_;
        ground_down_ = position.z;
        /* NED: smaller Down means higher altitude. */
        target_down_ = ground_down_ - static_cast<float>(config_.altitude_m);
        yaw_ = position.heading;
        xy_reset_ = position.xy_reset_counter;
        z_reset_ = position.z_reset_counter;
        heading_reset_ = position.heading_reset_counter;
        enter(Phase::Preparing, now, "Preparing the Offboard stream.");
    }
    else if (elapsed > 30.0)
    {
        auto problem = vehicle_.readiness_problem();
        if (problem.empty())
        {
            problem = "Waiting for the aircraft to be landed.";
        }
        fail(problem.c_str());
    }
    else if (now - last_wait_log_ >= std::chrono::seconds(2))
    {
        auto problem = vehicle_.readiness_problem();
        if (problem.empty())
        {
            problem = "Waiting for the aircraft to be landed.";
        }
        RCLCPP_WARN(vehicle_.get_logger(), "%s", problem.c_str());
        last_wait_log_ = now;
    }
}

void Mission::prepare_control(Clock::time_point now, double elapsed)
{
    ++prepared_updates_;
    if (vehicle_.armed())
    {
        fail("Aircraft armed before this mission requested it. External control stopped.");
    }
    else if (elapsed >= 3.0 && prepared_updates_ >= 30 && vehicle_.preflight_ok())
    {
        /* Three wall seconds provide >1 simulated second at your 0.5 speed. */
        vehicle_.request_offboard();
        enter(Phase::Offboard, now, "Requesting Offboard mode.");
    }
    else if (elapsed > 30.0)
    {
        fail("Preflight checks did not pass. Check QGroundControl and PX4 messages.");
    }
}

void Mission::confirm_offboard(Clock::time_point now, double elapsed)
{
    if (vehicle_.armed())
    {
        fail("Aircraft armed outside this mission's arming step. External control stopped.");
    }
    else if (vehicle_.offboard())
    {
        vehicle_.arm();
        enter(Phase::Arming, now, "Offboard confirmed. Requesting normal arming.");
    }
    else if (elapsed > 10.0)
    {
        fail("Offboard mode was not confirmed.");
    }
}

void Mission::confirm_arming(Clock::time_point now, double elapsed)
{
    if (vehicle_.armed())
    {
        enter(Phase::Takeoff, now, "Arming confirmed. Climbing to the configured height.");
    }
    else if (elapsed > 10.0)
    {
        fail("Arming was not confirmed. Check PX4/QGC for the rejection reason.");
    }
}

void Mission::fly(Clock::time_point now, double elapsed)
{
    const auto& position = vehicle_.position();
    if (!vehicle_.armed())
    {
        fail("Aircraft disarmed before the landing phase.");
        return;
    }
    if (std::hypot(position.x - north_, position.y - east_) > config_.max_radius_m ||
        ground_down_ - position.z > 2.0F)
    {
        begin_landing(now, true);
        return;
    }
    if (phase_ == Phase::Paused)
    {
        if (elapsed >= 30.0)
        {
            RCLCPP_WARN(vehicle_.get_logger(), "Pause timed out. Requesting recovery landing.");
            begin_landing(now, true);
        }
        return;
    }
    if (phase_ == Phase::Takeoff)
    {
        settled_updates_ = !vehicle_.landed() && at_target() ? settled_updates_ + 1 : 0;
        if (settled_updates_ >= 10)
        {
            enter(Phase::Hover, now, "Height reached. Holding for the configured hover duration.");
        }
        else if (elapsed > 30.0)
        {
            begin_landing(now, true);
        }
    }
    else if (phase_ == Phase::Hover && elapsed >= config_.hover_s)
    {
        if (!waypoints_.empty())
        {
            select_waypoint(now);
        }
        else
        {
            begin_landing(now, false);
        }
    }
    else if (phase_ != Phase::Hover)
    {
        move_horizontally(now, elapsed);
    }
}

void Mission::move_horizontally(Clock::time_point now, double elapsed)
{
    const auto& waypoint = waypoints_[waypoint_index_];
    if (phase_ == Phase::HoldWaypoint)
    {
        if (elapsed >= waypoint.hold_seconds)
        {
            advance_waypoint(now);
        }
        return;
    }

    /* Require low speed and ten consecutive in-tolerance updates before advancing. */
    settled_updates_ = !vehicle_.landed() && at_target() ? settled_updates_ + 1 : 0;
    if (settled_updates_ >= 10)
    {
        if (waypoint.hold_seconds > 0.0)
        {
            enter(Phase::HoldWaypoint, now, "Waypoint reached. Holding before the next leg.");
        }
        else
        {
            advance_waypoint(now);
        }
    }
    else if (elapsed > 30.0)
    {
        begin_landing(now, true);
    }
}

void Mission::select_waypoint(Clock::time_point now)
{
    /* Convert a route offset into a target in the same NED frame as PX4 telemetry. */
    const auto& waypoint = waypoints_[waypoint_index_];
    target_north_ = north_ + waypoint.north;
    target_east_ = east_ + waypoint.east;
    enter(Phase::Travel, now, "Following the next local waypoint.");
    RCLCPP_INFO(vehicle_.get_logger(), "Waypoint %zu/%zu: N=%.2f E=%.2f D=%.2f",
        waypoint_index_ + 1, waypoints_.size(), target_north_, target_east_, target_down_);
}

void Mission::advance_waypoint(Clock::time_point now)
{
    ++waypoint_index_;
    if (waypoint_index_ < waypoints_.size())
    {
        select_waypoint(now);
    }
    else
    {
        begin_landing(now, false);
    }
}

void Mission::update_landing(Clock::time_point now, double elapsed)
{
    if (vehicle_.landed() && !vehicle_.armed())
    {
        enter(recovery_landing_ ? Phase::Failed : Phase::Done, now,
            recovery_landing_ ? "Recovery landing confirmed; mission failed." :
                "Mission complete: landed and disarmed.");
    }
    else if (vehicle_.landing())
    {
        land_mode_confirmed_ = true; /* PX4 now owns the descent. Stop Offboard streaming. */
    }
    else if (vehicle_.armed() && (land_mode_confirmed_ || !vehicle_.offboard()))
    {
        fail("Flight mode changed during landing. External control stopped.");
    }
    else if (vehicle_.armed() && vehicle_.offboard())
    {
        /* Keep control alive while PX4 processes the land request. */
        if (vehicle_.position_ready() && !frame_changed())
        {
            vehicle_.hold_position(target_north_, target_east_, target_down_, yaw_);
        }
        if (now - last_land_request_ >= std::chrono::seconds(1))
        {
            vehicle_.land();
            last_land_request_ = now;
        }
    }
    if (!finished() && elapsed > 60.0)
    {
        fail("Landing/disarming was not confirmed. External control stopped; use QGC.");
    }
}

bool Mission::finished() const
{
    return phase_ == Phase::Done || phase_ == Phase::Failed;
}

bool Mission::succeeded() const
{
    return phase_ == Phase::Done;
}

void Mission::enter(Phase phase, Clock::time_point now, const char* message)
{
    phase_ = phase;
    phase_started_ = now;
    settled_updates_ = 0;
    RCLCPP_INFO(vehicle_.get_logger(), "%s", message);
}

void Mission::begin_landing(Clock::time_point now, bool recovery)
{
    recovery_landing_ = recovery;
    vehicle_.land();
    last_land_request_ = now;
    enter(Phase::Landing, now, recovery ?
        "Flight checks failed. Requesting recovery landing." : "Flight sequence finished. Requesting landing.");
}

void Mission::fail(const char* message)
{
    phase_ = Phase::Failed;
    /* No force-disarm or mode override: PX4 retains its configured failsafe behavior. */
    RCLCPP_ERROR(vehicle_.get_logger(), "%s", message);
}

bool Mission::at_target() const
{
    const auto& position = vehicle_.position();
    return position.v_xy_valid && position.v_z_valid &&
        std::hypot(position.x - target_north_, position.y - target_east_, position.z - target_down_) < 0.15F &&
        std::hypot(position.vx, position.vy, position.vz) < 0.20F;
}

bool Mission::frame_changed() const
{
    const auto& position = vehicle_.position();
    return position.xy_reset_counter != xy_reset_ || position.z_reset_counter != z_reset_ ||
        position.heading_reset_counter != heading_reset_;
}
