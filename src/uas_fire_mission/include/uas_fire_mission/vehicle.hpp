#pragma once

#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/rclcpp.hpp>

/** Receives the aircraft's PX4 telemetry through ROS 2. */
class Vehicle : public rclcpp::Node
{
    public:
        Vehicle();

    private:
        void handle_position(const px4_msgs::msg::VehicleLocalPosition& position);

        /* Keep the subscription alive for this node's lifetime. */
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr
            position_subscription_;
};
