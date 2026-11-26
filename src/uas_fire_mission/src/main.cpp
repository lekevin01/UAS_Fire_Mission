/**
 * @file main.cpp
 * @brief Starts the Vehicle node and runs its telemetry callbacks.
 *
 * ROS initialization -> Vehicle construction -> callback processing -> shutdown.
 * @see https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html
 */

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "uas_fire_mission/vehicle.hpp"

int main(int argc, char* argv[])
{
    /* Initialize ROS and let it read its command-line arguments. */
    rclcpp::init(argc, argv);

    /* Construct Vehicle, then process its callbacks until Ctrl+C. */
    rclcpp::spin(std::make_shared<Vehicle>());

    /* Release the ROS context when callback processing ends. */
    rclcpp::shutdown();
    return 0;
}
