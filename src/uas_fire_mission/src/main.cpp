/**
 * @file main.cpp
 * @brief Loads settings, serves pause/resume requests, and runs the SITL mission timer.
 *
 * main connects the timer and operator service to Mission; Vehicle handles PX4 topics.
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html
 */

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "uas_fire_mission/mission.hpp"
#include "uas_fire_mission/vehicle.hpp"

namespace
{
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
        config.max_radius_m = vehicle.declare_parameter<double>("max_radius_m", config.max_radius_m);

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
        if (!fly && config.route != "hover")
        {
            RCLCPP_ERROR(vehicle.get_logger(), "Flight routes require fly:=true.");
            return false;
        }
        return true;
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

    if (fly)
    {
        Mission mission(*vehicle, config);
        if (mission.finished())
        {
            rclcpp::shutdown();
            return 1;
        }

        /* A standard ROS service requests a state change; Mission validates and executes it. */
        auto pause_service = vehicle->create_service<std_srvs::srv::SetBool>(
            "mission/pause",
            [&mission](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                std::shared_ptr<std_srvs::srv::SetBool::Response> response)
            {
                response->success = mission.set_paused(request->data);
                if (!response->success)
                {
                    response->message = "Rejected: requires healthy armed Offboard waypoint flight "
                        "and a pause shorter than 30 seconds.";
                }
                else
                {
                    response->message = request->data ?
                        "Pause accepted; holding position at the route altitude." :
                        "Resume accepted; continuing toward the current waypoint.";
                }
            });
        RCLCPP_INFO(vehicle->get_logger(),
            "Service /mission/pause: true pauses waypoint flight, false resumes. Pause limit: 30 s.");

        auto timer = vehicle->create_wall_timer(std::chrono::milliseconds(100), [&mission]()
        {
            mission.update(Mission::Clock::now());
            if (mission.finished())
            {
                rclcpp::shutdown();
            }
        });

        /* One executor thread processes telemetry and mission updates in sequence. */
        rclcpp::spin(vehicle);
        result = mission.succeeded() ? 0 : 1;
    }
    else
    {
        RCLCPP_INFO(vehicle->get_logger(), "Observing telemetry. Flight is disabled.");
        rclcpp::spin(vehicle);
    }

    rclcpp::shutdown();
    return result;
}
