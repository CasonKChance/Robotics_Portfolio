#include <project_8_localizing_treasure_hunting_robot/TelemetryDashboard.h>

#include "rclcpp/rclcpp.hpp"

#include <memory>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TelemetryDashboard>());
  rclcpp::shutdown();

  return 0;
}
