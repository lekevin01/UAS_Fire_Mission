/**
 * @file flight_mission.hpp
 * @brief Bounded local flight sequence for PX4 SITL; no GPS requirement.
 */

#pragma once

#include "vehicle/vehicle_interface.hpp"

#include <functional>
#include <string>
#include <vector>

/** Horizontal offsets from the launch position, in the estimator's NED axes. */
struct RouteOffset
{
    float north_m{};
    float east_m{};
};

struct MissionConfig
{
    float height_m{1.0f};
    float hover_s{5.0f};
    float max_radius_m{3.0f};
    float max_height_m{2.0f};
    float arrival_tolerance_m{0.15f};
    float settle_speed_m_s{0.20f};

    std::chrono::milliseconds telemetry_max_age{3000};
    std::chrono::milliseconds ready_timeout{60000};
    std::chrono::milliseconds transition_timeout{15000};
    std::chrono::milliseconds travel_timeout{45000};
    std::chrono::milliseconds landing_timeout{90000};
    std::chrono::milliseconds prestream_duration{3000};
    std::chrono::milliseconds settle_duration{1000};
    std::chrono::milliseconds poll_interval{100};

    /** Empty means hover only. A nonempty route is followed, then returns home. */
    std::vector<RouteOffset> route;
};

enum class MissionPhase
{
    Idle,
    WaitingForState,
    PreparingOffboard,
    Arming,
    Ascending,
    Hovering,
    FollowingRoute,
    Returning,
    Landing,
    Completed,
    Aborted
};

struct MissionResult
{
    bool success{};
    bool landing_confirmed{};
    std::string message;
};

/** Injectable timing makes mission decisions testable without an aircraft. */
struct MissionHooks
{
    std::function<TimePoint()> now;
    std::function<void(std::chrono::milliseconds)> wait;
    std::function<bool()> cancelled;
    std::function<void(const std::string&)> report;
};

MissionHooks make_wall_clock_hooks();
std::string validate_config(const MissionConfig& config);
std::string local_readiness_problem(const VehicleState& state, TimePoint now,
                                    std::chrono::milliseconds max_age);

class FlightMission
{
    public:
        explicit FlightMission(VehicleInterface& vehicle,
                               MissionHooks hooks = make_wall_clock_hooks());

        /**
         * @brief Executes one bounded sequence from a grounded, disarmed start.
         * @param[in] config Local height, timing, envelope, and optional offsets.
         * @return Normal completion and observed landing/disarming status.
         * @note Calls blocking SDK operations through VehicleInterface. This
         *       method runs on the calling thread and does not create a thread.
         */
        MissionResult run(const MissionConfig& config);
        MissionPhase phase() const;

    private:
        enum class Failure
        {
            None,
            Cancelled,
            Disconnected,
            Telemetry,
            ControlChanged,
            Command,
            Timeout,
            Envelope
        };

        bool wait_for_ready();
        bool prepare_offboard();
        bool arm_and_confirm();
        bool move_and_settle(const LocalTarget& target);
        bool hold_position();
        bool land_and_confirm(bool send_request = true);
        bool guard_flight(VehicleState* checked_state = nullptr);
        bool command(const CommandResult& result, const std::string& operation);
        bool fail(Failure failure, const std::string& message);
        void enter(MissionPhase phase, const std::string& message);
        MissionResult recover();

        VehicleInterface& vehicle_;
        MissionHooks hooks_;
        MissionConfig config_;
        MissionPhase phase_{MissionPhase::Idle};
        Failure failure_{Failure::None};
        std::string error_;
        LocalPosition origin_;
        LocalTarget hover_target_;
        bool offboard_requested_{};
        bool arm_requested_{};
};
