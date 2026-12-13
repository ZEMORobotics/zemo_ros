#ifndef ZEMO_NAV2__NAVIGATION_BUNDLE_HPP_
#define ZEMO_NAV2__NAVIGATION_BUNDLE_HPP_

#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "zemo_nav2/planner_server.hpp"
#include "zemo_nav2/controller_server.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

namespace zemo_nav2
{

class CostmapManager : public rclcpp::Node
{
public:
  explicit CostmapManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CostmapManager();

private:
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::shared_ptr<zemo_nav2::PlannerServer> planner_;
  std::shared_ptr<zemo_nav2::ControllerServer> controller_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
};

}  // namespace zemo_nav2

#endif  // ZEMO_NAV2__NAVIGATION_BUNDLE_HPP_