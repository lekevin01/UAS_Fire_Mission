/**
 * @file main.cpp
 * @brief Loads a mission profile, serves pause/resume, publishes mission state, and runs the SITL timer.
 *
 * main connects the timer, pause service, and state topic to Mission; Vehicle
 * handles PX4 topics.  The pause service is always advertised so clients get a
 * structured rejection when flight is disabled or not in a pausable phase.
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html
 */

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "uas_fire_mission/mission.hpp"
#include "uas_fire_mission/msg/mission_state.hpp"
#include "uas_fire_mission/vehicle.hpp"

namespace
{
    constexpr auto kStatePeriod = std::chrono::milliseconds(100);
    constexpr auto kObserveStatePeriod = std::chrono::milliseconds(500);

    /** @brief Read startup parameters and preserve the existing move/square command aliases. */
    bool read_parameters(Vehicle& vehicle, bool& fly, Mission::Config& config)
    {
        fly = vehicle.declare_parameter<bool>("fly", false);
        const bool move = vehicle.declare_parameter<bool>("move", false);
        const bool square = vehicle.declare_parameter<bool>("square", false);
        config.route = vehicle.declare_parameter<std::string>("route", config.route);
        config.altitude_m = vehicle.declare_parameter<double>("altitude_m", config.altitude_m);
        config.leg_m = vehicle.declare_parameter<double>("leg_m", config.leg_m);
        config.search_length_m = vehicle.declare_parameter<double>("search_length_m", config.search_length_m);
        config.search_width_m = vehicle.declare_parameter<double>("search_width_m", config.search_width_m);
        config.lane_spacing_m = vehicle.declare_parameter<double>("lane_spacing_m", config.lane_spacing_m);
        config.hover_s = vehicle.declare_parameter<double>("hover_s", config.hover_s);
        config.waypoint_hold_s = vehicle.declare_parameter<double>("waypoint_hold_s", config.waypoint_hold_s);
        config.pause_timeout_s = vehicle.declare_parameter<double>("pause_timeout_s", config.pause_timeout_s);
        config.max_radius_m = vehicle.declare_parameter<double>("max_radius_m", config.max_radius_m);
        config.room_x_min_m = vehicle.declare_parameter<double>("room_x_min_m", config.room_x_min_m);
        config.room_x_max_m = vehicle.declare_parameter<double>("room_x_max_m", config.room_x_max_m);
        config.room_y_min_m = vehicle.declare_parameter<double>("room_y_min_m", config.room_y_min_m);
        config.room_y_max_m = vehicle.declare_parameter<double>("room_y_max_m", config.room_y_max_m);
        config.room_yaw_deg = vehicle.declare_parameter<double>("room_yaw_deg", config.room_yaw_deg);
        config.max_height_m = vehicle.declare_parameter<double>("max_height_m", config.max_height_m);

        if ((move && square) || ((move || square) && config.route != "hover"))
        {
            RCLCPP_ERROR(vehicle.get_logger(), "Choose one route selector: route, move, or square.");
            return false;
        }
        if (move)
        {
            config.route = "north_return";
        }
        else if (square)
        {
            config.route = "square";
        }
        /* A profile may be loaded for observation; only fly=true constructs a Mission. */
        return true;
    }

    /** @brief Fill one /mission/state message from the current mission snapshot. */
    void fill_state(
        Vehicle& vehicle,
        uas_fire_mission::msg::MissionState& message,
        bool fly,
        const Mission::Config& config,
        const Mission* mission)
    {
        message.header.stamp = vehicle.now();
        message.header.frame_id = "mission";
        message.flight_enabled = fly;
        message.route = config.route;
        if (mission != nullptr)
        {
            const auto state = mission->state();
            message.phase = state.phase;
            message.paused = state.paused;
            message.finished = state.finished;
            message.succeeded = state.succeeded;
            message.pause_remaining_s = static_cast<float>(state.pause_remaining_s);
            message.waypoint_index = static_cast<std::uint32_t>(state.waypoint_index);
            message.waypoint_count = static_cast<std::uint32_t>(state.waypoint_count);
            message.detail = state.detail;
            return;
        }
        message.phase = "disabled";
        message.paused = false;
        message.finished = false;
        message.succeeded = false;
        message.pause_remaining_s = 0.0F;
        message.waypoint_index = 0;
        message.waypoint_count = 0;
        message.detail = "Flight disabled; launch with fly:=true to enable the mission.";
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto vehicle = std::make_shared<Vehicle>();
    int result = 0;

    /* Flight remains opt-in; settings are fixed for this mission's lifetime. */
    bool fly = false;
    Mission::Config config;
    if (!read_parameters(*vehicle, fly, config))
    {
        rclcpp::shutdown();
        return 1;
    }

    std::unique_ptr<Mission> mission;
    if (fly)
    {
        mission = std::make_unique<Mission>(*vehicle, config);
        if (mission->finished())
        {
            rclcpp::shutdown();
            return 1;
        }
    }

    /* State is transient-local so late subscribers immediately see the latest phase. */
    auto state_publisher =
        vehicle->create_publisher<uas_fire_mission::msg::MissionState>(
            "mission/state",
            rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    auto publish_state = [&]()
    {
        uas_fire_mission::msg::MissionState message;
        fill_state(*vehicle, message, fly, config, mission.get());
        state_publisher->publish(message);
    };

    /* Keep the command interface stable: reject with a reason instead of hiding the service. */
    auto pause_service = vehicle->create_service<std_srvs::srv::SetBool>(
        "mission/pause",
        [&mission](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
            if (!mission)
            {
                response->success = false;
                response->message = "Rejected: flight is disabled (launch with fly:=true).";
                return;
            }
            const auto outcome = mission->set_paused(request->data);
            response->success = outcome.success;
            response->message = outcome.message;
        });
    RCLCPP_INFO(vehicle->get_logger(),
        "Service /mission/pause: true pauses waypoint flight, false resumes. Pause limit: %.1f s.",
        config.pause_timeout_s);
    RCLCPP_INFO(vehicle->get_logger(),
        "Publishing /mission/state at %.1f Hz.",
        fly ? 1000.0 / kStatePeriod.count() : 1000.0 / kObserveStatePeriod.count());

    if (fly)
    {
        publish_state();
        auto timer = vehicle->create_wall_timer(kStatePeriod, [&]()
        {
            mission->update(Mission::Clock::now());
            publish_state();
            if (mission->finished())
            {
                rclcpp::shutdown();
            }
        });

        /* One executor thread processes telemetry, service, and mission updates in sequence. */
        rclcpp::spin(vehicle);
        result = mission->succeeded() ? 0 : 1;
    }
    else
    {
        RCLCPP_INFO(vehicle->get_logger(),
            "Observing telemetry. Profile route=%s; flight is disabled; pause requests are rejected.",
            config.route.c_str());
        publish_state();
        auto state_timer = vehicle->create_wall_timer(kObserveStatePeriod, publish_state);
        (void)state_timer;
        rclcpp::spin(vehicle);
    }

    rclcpp::shutdown();
    return result;
}
