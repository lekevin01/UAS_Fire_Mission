/**
 * @file mission.hpp
 * @brief Declares the configurable SITL flight mission and its local waypoint plan.
 *
 * Mission owns the sequence; Vehicle owns communication with PX4.
 * @see https://docs.px4.io/main/en/ros2/offboard_control
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

class Vehicle;

/** @brief Advances the flight sequence when main.cpp's 100 ms timer calls update(). */
class Mission
{
    public:
        using Clock = std::chrono::steady_clock;

        /**
         * @brief Startup settings for one flight; lengths are metres and times are wall seconds.
         * Accepted routes: hover, north_return, square, and search.
         */
        struct Config
        {
            std::string route{"hover"};
            double altitude_m{1.0};
            double leg_m{1.0};
            double search_length_m{1.0};
            double search_width_m{1.0};
            double lane_spacing_m{0.5};
            double hover_s{5.0};
            double waypoint_hold_s{2.0};
            double pause_timeout_s{30.0};
            double max_radius_m{2.0};

            /* Allowed aircraft-centre offsets from takeoff, in the rotated room frame. */
            double room_x_min_m{-0.75};
            double room_x_max_m{5.25};
            double room_y_min_m{-0.75};
            double room_y_max_m{4.0};
            double room_yaw_deg{0.0};
            double max_height_m{2.0};
        };

        explicit Mission(Vehicle& vehicle, const Config& config,
            Clock::time_point now = Clock::now());
        /** @brief Check feedback and advance one step; main calls this every 100 ms. */
        void update(Clock::time_point now);

        /** @brief Outcome of a pause/resume request, suitable for a service response. */
        struct PauseResult
        {
            bool success;
            std::string message;
        };

        /** @brief Read-only snapshot published on /mission/state. */
        struct State
        {
            std::string phase;
            bool paused;
            bool finished;
            bool succeeded;
            double pause_remaining_s;
            std::size_t waypoint_index;
            std::size_t waypoint_count;
            std::string route;
            std::string detail;
        };

        /**
         * @brief Pause waypoint flight at the current horizontal position, or resume its waypoint.
         * Rejects requests outside healthy, armed Offboard waypoint flight. Altitude stays fixed.
         * Repeated requests are harmless; a pause expires after pause_timeout_s wall seconds.
         */
        PauseResult set_paused(bool paused, Clock::time_point now = Clock::now());
        /** @brief Current phase, pause timeout, waypoint progress, and last detail message. */
        State state(Clock::time_point now = Clock::now()) const;
        /** @brief True after either successful completion or a failure. */
        bool finished() const;
        bool succeeded() const;

    private:
        /* Each state waits for feedback before allowing the next flight action. */
        enum class Phase
        {
            Waiting,
            Preparing,
            Offboard,
            Arming,
            Takeoff,
            Hover,
            Travel,
            HoldWaypoint,
            Paused,
            Landing,
            Done,
            Failed
        };

        /* Separate functions keep readiness, mode changes, flight, and landing readable. */
        void wait_for_vehicle(Clock::time_point now, double elapsed);
        void prepare_control(Clock::time_point now, double elapsed);
        void confirm_offboard(Clock::time_point now, double elapsed);
        void confirm_arming(Clock::time_point now, double elapsed);
        void fly(Clock::time_point now, double elapsed);
        /** @brief Follow the waypoint list, confirming each arrival before advancing. */
        void move_horizontally(Clock::time_point now, double elapsed);
        void select_waypoint(Clock::time_point now);
        void advance_waypoint(Clock::time_point now);
        void update_landing(Clock::time_point now, double elapsed);

        bool configure_route(std::string& problem);
        void make_search_waypoints();
        /** @brief Test room coordinates; planned targets use an extra 0.25 m inset. */
        bool inside_room(double x, double y, double margin) const;
        /** @brief Describe an estimated-position limit violation, or return nullptr. */
        const char* flight_limit_problem() const;

        void enter(Phase phase, Clock::time_point now, const std::string& message);
        void begin_landing(Clock::time_point now, bool recovery);
        void fail(const char* message);
        bool at_target() const;
        bool frame_changed() const;
        const char* phase_name() const;

        Vehicle& vehicle_;
        Config config_;

        /** @brief A room-frame offset from takeoff, in metres, and a hold time in seconds. */
        struct Waypoint
        {
            float x;
            float y;
            double hold_seconds;
        };
        std::vector<Waypoint> waypoints_;
        std::size_t waypoint_index_{};
        Phase phase_{Phase::Waiting};
        Clock::time_point phase_started_;
        std::string detail_{"Waiting for telemetry and preflight checks."};
        Clock::time_point last_mode_request_{};
        Clock::time_point last_land_request_{};
        Clock::time_point last_wait_log_{};

        /* The captured origin stays fixed; targets change as each waypoint is selected. */
        float north_{};
        float east_{};
        float target_north_{};
        float target_east_{};
        float ground_down_{};
        float target_down_{};
        float yaw_{};
        double room_cos_{1.0};
        double room_sin_{};
        std::uint8_t xy_reset_{};
        std::uint8_t z_reset_{};
        std::uint8_t heading_reset_{};

        unsigned prepared_updates_{};
        unsigned settled_updates_{};
        bool recovery_landing_{};
        bool land_mode_confirmed_{};
};
