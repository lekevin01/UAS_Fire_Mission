#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "uas_fire_mission/vehicle.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    /* Dispatch telemetry callbacks until Ctrl+C requests shutdown. */
    rclcpp::spin(std::make_shared<Vehicle>());

    rclcpp::shutdown();
    return 0;
}
