/**
 * @file vehicle.hpp
 * @brief Declares the Vehicle node, its callback, and its subscription member.
 *
 * The header describes the class; vehicle.cpp implements its behavior.
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html#write-the-subscriber-node
 */

#pragma once

#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <rclcpp/rclcpp.hpp>

/**
 * @brief A ROS 2 node that receives PX4's local position estimate.
 * Inheriting Node provides create_subscription(), get_logger(), and get_clock().
 */
class Vehicle : public rclcpp::Node
{
    public:
        /** @brief Creates the node and registers its position subscription. */
        Vehicle();

    private:
        /**
         * @brief Checks and prints one position estimate received by the callback.
         * @param position PX4 message: x is North, y East, and z Down, in metres.
         */
        void handle_position(const px4_msgs::msg::VehicleLocalPosition& position);

        /* Keep the subscription object alive so incoming messages reach the callback. */
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr
            position_subscription_;
};
