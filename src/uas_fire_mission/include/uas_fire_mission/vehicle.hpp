/**
 * @file vehicle.hpp
 * @brief Declares PX4 telemetry access and flight-command functions.
 *
 * Vehicle handles ROS topics. Mission decides when to request flight actions.
 * @see https://docs.px4.io/main/en/ros2/offboard_control
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

/** @brief Connects the mission to PX4 through ROS 2 publishers and subscribers. */
class Vehicle : public rclcpp::Node
{
    public:
        Vehicle();

        /** @brief Require recent aircraft-status and landing-detector updates. */
        bool flight_state_fresh() const;
        /** @brief Require a recent, valid, finite local position and heading. */
        bool position_ready() const;
        /** @brief Explain the first missing, stale, or invalid telemetry input. */
        std::string readiness_problem() const;

        /* Report the state received from PX4's status and landing-detector messages. */
        bool armed() const;
        bool landed() const;
        bool offboard() const;
        bool landing() const;
        bool preflight_ok() const;
        bool failsafe() const;
        const px4_msgs::msg::VehicleLocalPosition& position() const;

        /** @brief Publish the Offboard heartbeat and a NED position target. */
        void hold_position(float north, float east, float down, float yaw);
        void request_offboard();
        void arm();
        void land();

    private:
        using Clock = std::chrono::steady_clock;

        void handle_position(const px4_msgs::msg::VehicleLocalPosition& position);
        void send_command(std::uint32_t command, float param1 = 0.0F, float param2 = 0.0F);

        /* Single-threaded spin processes these callbacks and the mission timer. */
        px4_msgs::msg::VehicleLocalPosition position_{};
        px4_msgs::msg::VehicleStatus status_{};
        px4_msgs::msg::VehicleLandDetected land_state_{};
        Clock::time_point position_received_{};
        Clock::time_point status_received_{};
        Clock::time_point land_received_{};

        /* Owning these subscription objects keeps the callbacks registered. */
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_subscription_;
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription_;
        rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_subscription_;
        rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr command_ack_subscription_;

        /* Publishers carry requests to PX4; PX4 still controls the motors. */
        rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr control_publisher_;
        rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr position_publisher_;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr command_publisher_;
};
