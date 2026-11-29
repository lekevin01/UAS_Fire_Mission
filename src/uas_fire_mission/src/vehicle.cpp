/**
 * @file vehicle.cpp
 * @brief Receives PX4 state and publishes Offboard, arm, and land requests.
 *
 * Topic suffixes follow the installed message definitions. Flight progress is
 * confirmed from telemetry rather than assumed after publishing a command.
 * @see https://docs.px4.io/main/en/ros2/offboard_control
 */

#include <cmath>
#include <limits>
#include <string>

#include "uas_fire_mission/vehicle.hpp"

namespace
{
    constexpr std::uint16_t companion_component_id{191};

    /* PX4 version zero has no suffix; later versions use names such as _v1. */
    std::string topic_name(const std::string& base, std::uint32_t version)
    {
        return version == 0 ? base : base + "_v" + std::to_string(version);
    }

    /* Meanings come from VehicleCommandAck, which follows MAVLink COMMAND_ACK. */
    const char* command_result_text(std::uint8_t result)
    {
        using Ack = px4_msgs::msg::VehicleCommandAck;
        switch (result)
        {
            case Ack::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED: return "temporarily rejected";
            case Ack::VEHICLE_CMD_RESULT_DENIED: return "denied";
            case Ack::VEHICLE_CMD_RESULT_UNSUPPORTED: return "unsupported";
            case Ack::VEHICLE_CMD_RESULT_FAILED: return "failed";
            default: return "not accepted";
        }
    }
}

Vehicle::Vehicle()
    : Node("vehicle")
{
    const auto qos = rclcpp::SensorDataQoS();

    /* Each callback saves the message and its local receipt time. */
    position_subscription_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        topic_name("/fmu/out/vehicle_local_position",
            px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION),
        qos,
        [this](px4_msgs::msg::VehicleLocalPosition::UniquePtr position)
        {
            handle_position(*position);
        });

    status_subscription_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        topic_name("/fmu/out/vehicle_status", px4_msgs::msg::VehicleStatus::MESSAGE_VERSION),
        qos,
        [this](px4_msgs::msg::VehicleStatus::UniquePtr status)
        {
            if (status_received_ == Clock::time_point{} || status_.nav_state != status->nav_state ||
                status_.arming_state != status->arming_state ||
                status_.pre_flight_checks_pass != status->pre_flight_checks_pass ||
                status_.failsafe != status->failsafe)
            {
                RCLCPP_INFO(get_logger(), "PX4 mode=%u, preflight=%s, armed=%s, failsafe=%s",
                    static_cast<unsigned>(status->nav_state),
                    status->pre_flight_checks_pass ? "pass" : "not ready",
                    status->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED ? "yes" : "no",
                    status->failsafe ? "yes" : "no");
            }
            status_ = *status;
            status_received_ = Clock::now();
        });

    land_subscription_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
        topic_name("/fmu/out/vehicle_land_detected",
            px4_msgs::msg::VehicleLandDetected::MESSAGE_VERSION),
        qos,
        [this](px4_msgs::msg::VehicleLandDetected::UniquePtr state)
        {
            land_state_ = *state;
            land_received_ = Clock::now();
        });

    /* Log rejections addressed to this companion; status still confirms actual flight progress. */
    command_ack_subscription_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
        topic_name("/fmu/out/vehicle_command_ack", px4_msgs::msg::VehicleCommandAck::MESSAGE_VERSION),
        qos,
        [this](px4_msgs::msg::VehicleCommandAck::UniquePtr ack)
        {
            using Ack = px4_msgs::msg::VehicleCommandAck;
            if (ack->target_system != status_.system_id || ack->target_component != companion_component_id ||
                ack->result == Ack::VEHICLE_CMD_RESULT_ACCEPTED ||
                ack->result == Ack::VEHICLE_CMD_RESULT_IN_PROGRESS)
            {
                return;
            }
            RCLCPP_WARN(get_logger(), "PX4 command %u: %s (result=%u, detail1=%u, detail2=%d)",
                static_cast<unsigned>(ack->command), command_result_text(ack->result),
                static_cast<unsigned>(ack->result), static_cast<unsigned>(ack->result_param1),
                static_cast<int>(ack->result_param2));
        });

    control_publisher_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", 10);
    position_publisher_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        topic_name("/fmu/in/trajectory_setpoint",
            px4_msgs::msg::TrajectorySetpoint::MESSAGE_VERSION), 10);
    command_publisher_ = create_publisher<px4_msgs::msg::VehicleCommand>(
        topic_name("/fmu/in/vehicle_command", px4_msgs::msg::VehicleCommand::MESSAGE_VERSION), 10);
}

bool Vehicle::flight_state_fresh() const
{
    const auto now = Clock::now();
    /* Status topics can arrive slowly with your 0.5-speed simulation. */
    return status_received_ != Clock::time_point{} && land_received_ != Clock::time_point{} &&
        now - status_received_ < std::chrono::seconds(5) &&
        now - land_received_ < std::chrono::seconds(5);
}

bool Vehicle::position_ready() const
{
    return position_received_ != Clock::time_point{} &&
        Clock::now() - position_received_ < std::chrono::seconds(2) &&
        position_.xy_valid && position_.z_valid && std::isfinite(position_.x) &&
        std::isfinite(position_.y) && std::isfinite(position_.z) &&
        std::isfinite(position_.heading);
}

std::string Vehicle::readiness_problem() const
{
    const auto now = Clock::now();
    if (position_received_ == Clock::time_point{})
    {
        return "No local-position messages. Check PX4, the DDS Agent, and ROS setup in this terminal.";
    }
    if (now - position_received_ >= std::chrono::seconds(2))
    {
        return "Local position is stale. Check that Gazebo is playing and the DDS connection is active.";
    }
    if (!position_ready())
    {
        return "Local position or heading is invalid. Check the PX4 estimator in QGroundControl.";
    }
    if (status_received_ == Clock::time_point{})
    {
        return "No vehicle-status messages. Check the published vehicle_status topic and message version.";
    }
    if (now - status_received_ >= std::chrono::seconds(5))
    {
        return "Vehicle-status messages are stale. Check PX4 and the DDS Agent.";
    }
    if (land_received_ == Clock::time_point{})
    {
        return "No landing-detector messages. Check the vehicle_land_detected topic.";
    }
    if (now - land_received_ >= std::chrono::seconds(5))
    {
        return "Landing-detector messages are stale. Check PX4 and the DDS Agent.";
    }
    return {};
}

bool Vehicle::armed() const
{
    return status_.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
}

bool Vehicle::landed() const
{
    return land_state_.landed;
}

bool Vehicle::offboard() const
{
    return status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

bool Vehicle::landing() const
{
    return status_.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
}

bool Vehicle::preflight_ok() const
{
    return status_.pre_flight_checks_pass;
}

bool Vehicle::failsafe() const
{
    return status_.failsafe;
}

const px4_msgs::msg::VehicleLocalPosition& Vehicle::position() const
{
    return position_;
}

void Vehicle::hold_position(float north, float east, float down, float yaw)
{
    /* Only position control is enabled; value initialization clears other flags. */
    px4_msgs::msg::OffboardControlMode control{};
    control.timestamp = get_clock()->now().nanoseconds() / 1000;
    control.position = true;
    control_publisher_->publish(control);

    px4_msgs::msg::TrajectorySetpoint target{};
    target.timestamp = control.timestamp;
    target.position = {north, east, down};
    target.yaw = yaw;
    position_publisher_->publish(target);
}

void Vehicle::request_offboard()
{
    /* PX4 custom-mode selection: enable custom mode (1), select Offboard (6). */
    send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0F, 6.0F);
}

void Vehicle::arm()
{
    /* param1=1 requests normal arming. No force-arm override is used. */
    send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0F);
}

void Vehicle::land()
{
    send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
}

void Vehicle::send_command(std::uint32_t command, float param1, float param2)
{
    px4_msgs::msg::VehicleCommand request{};
    request.timestamp = get_clock()->now().nanoseconds() / 1000;
    request.command = command;
    request.param1 = param1;
    request.param2 = param2;
    /* Unspecified geographic coordinates make a land request use the current location. */
    request.param5 = std::numeric_limits<double>::quiet_NaN();
    request.param6 = std::numeric_limits<double>::quiet_NaN();
    request.param7 = std::numeric_limits<float>::quiet_NaN();
    request.target_system = static_cast<std::uint8_t>(status_.system_id);
    request.target_component = status_.component_id;
    request.source_system = request.target_system;
    request.source_component = companion_component_id;
    request.from_external = true;
    command_publisher_->publish(request);
}

void Vehicle::handle_position(const px4_msgs::msg::VehicleLocalPosition& position)
{
    position_ = position;
    position_received_ = Clock::now();

    if (!position_ready())
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Waiting for a valid local position estimate.");
        return;
    }

    /* Throttle logging only; every received update still refreshes the stored state. */
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "Local position [m]: N=%.2f E=%.2f D=%.2f", position.x, position.y, position.z);
}
