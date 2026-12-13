#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "zemo_nav2/collision_detector.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<zemo_nav2::CollisionDetector>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();

  return 0;
}