#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "trajectory_reference_bridge/trajectory_reference_bridge_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Single-threaded on purpose: the timer, the action callbacks and the subscriptions never run at the same time.
  rclcpp::spin(std::make_shared<trajectory_reference_bridge::TrajectoryReferenceBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
