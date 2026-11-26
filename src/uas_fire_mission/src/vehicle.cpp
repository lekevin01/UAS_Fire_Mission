/**
 * @file vehicle.cpp
 * @brief Registers the PX4 position callback and prints valid NED estimates.
 *
 * Construction sets up the subscription. spin() in main.cpp dispatches updates
 * to the lambda, which forwards each message to handle_position().
 * @see https://docs.px4.io/main/en/ros2/user_guide#ros-2-subscriber-qos-settings
 * @see https://docs.px4.io/main/en/msg_docs/VehicleLocalPosition
 */

#include <string>

#include "uas_fire_mission/vehicle.hpp"

Vehicle::Vehicle()
    : Node("vehicle")
{
    /* "vehicle" is this node's name; position_topic identifies its input stream. */
    std::string position_topic = "/fmu/out/vehicle_local_position";

    /* Match PX4's versioned topic name, such as vehicle_local_position_v1. */
    if (px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION > 0)
    {
        position_topic += "_v" +
            std::to_string(px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION);
    }

    /*
     * [this] lets the lambda call this Vehicle's member function.
     * position owns the received message; *position accesses that message object.
     */
    auto on_position = [this](px4_msgs::msg::VehicleLocalPosition::UniquePtr position)
    {
        handle_position(*position);
    };

    /*
     * Register the topic, message type, delivery policy, and callback with ROS.
     * SensorDataQoS uses best-effort delivery, compatible with PX4 telemetry.
     */
    position_subscription_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        position_topic,
        rclcpp::SensorDataQoS(),
        on_position);

    RCLCPP_INFO(get_logger(), "Listening on %s", position_topic.c_str());
}

void Vehicle::handle_position(const px4_msgs::msg::VehicleLocalPosition& position)
{
    /* The estimator marks horizontal and vertical position validity separately. */
    if (!position.xy_valid || !position.z_valid)
    {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Waiting for a valid local position estimate.");
        return;
    }

    /* Print at most once per 1000 ms; the callback still handles every received update. */
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Local position [m]: N=%.2f E=%.2f D=%.2f",
        position.x, position.y, position.z);
}
