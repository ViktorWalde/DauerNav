#include "dauernav_vehicle/kinematics_node.hpp"
#include "rclcpp/rclcpp.hpp"

#include <memory>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dauernav_vehicle::KinematicsNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
