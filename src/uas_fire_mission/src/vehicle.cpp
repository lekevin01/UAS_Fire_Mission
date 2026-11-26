#include <string>

#include "uas_fire_mission/vehicle.hpp"

Vehicle::Vehicle()
    : Node("vehicle")
{
    std::string position_topic = "/fmu/out/vehicle_local_position";

    /* PX4 adds a topic suffix for message versions above zero. */
    if (px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION > 0)
    {
        position_topic += "_v" +
            std::to_string(px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION);
    }

    auto on_position = [this](px4_msgs::msg::VehicleLocalPosition::UniquePtr position)
    {
        handle_position(*position);
    };

    /* Sensor-data QoS matches PX4's best-effort telemetry delivery. */
    position_subscription_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        position_topic,
        rclcpp::SensorDataQoS(),
        on_position);

    RCLCPP_INFO(get_logger(), "Listening on %s", position_topic.c_str());
}

void Vehicle::handle_position(const px4_msgs::msg::VehicleLocalPosition& position)
{
    /* Respect the estimator's validity flags before reporting position. */
    if (!position.xy_valid || !position.z_valid)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Waiting for a valid local position estimate.");
        return;
    }

    /* Limit console output to once per second; callbacks still receive every update. */
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Local position [m]: N=%.2f E=%.2f D=%.2f",
        position.x, position.y, position.z);
}
