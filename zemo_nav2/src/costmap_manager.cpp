#include "zemo_nav2/costmap_manager.hpp"

#include <string>
#include <vector>


namespace zemo_nav2
{

// Kontejner ubacuje "-r __node:=<ime>" u argumente. Ako to prosledimo oba servera,
// oba bi dobila isto ime, pa tu remap-ove uklanjamo. Imena planner_server i
// controller_server su već fiksirana u njihovim konstruktorima.
static rclcpp::NodeOptions childOptions(
  const rclcpp::NodeOptions & parent, const std::string & params_file)
{
  rclcpp::NodeOptions opts = parent;
  std::vector<std::string> filtered;
  const auto & args = parent.arguments();

  for (size_t i = 0; i < args.size(); ++i) {
    const bool is_node_remap =
      (args[i] == "-r" || args[i] == "--remap") &&
      i + 1 < args.size() && args[i + 1].rfind("__node:=", 0) == 0;
    if (is_node_remap) {
      ++i;
      continue;
    }
    filtered.push_back(args[i]);
  }

  if (!params_file.empty()) {
    filtered.push_back("--ros-args");
    filtered.push_back("--params-file");
    filtered.push_back(params_file);
  }
  opts.arguments(filtered);
  return opts;
}

CostmapManager::CostmapManager(const rclcpp::NodeOptions & options)
: rclcpp::Node("zemo_navigation_bundle", options)
{
  declare_parameter("params_file", std::string(""));
  const std::string params_file = get_parameter("params_file").as_string();
  if (params_file.empty()) {
    RCLCPP_WARN(get_logger(), "params_file is empty, servers will use default parameters!");
  }

  const auto child_opts = childOptions(options, params_file);

  // Jedan costmap, ime "costmap", namespace "costmap" -> FQN /costmap/costmap
  costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "costmap", std::string{get_namespace()}, "costmap",
    get_parameter("use_sim_time").as_bool());

  planner_ = std::make_shared<zemo_nav2::PlannerServer>(child_opts, costmap_);
  controller_ = std::make_shared<zemo_nav2::ControllerServer>(child_opts, costmap_);

  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor_->add_node(costmap_->get_node_base_interface());
  executor_->add_node(planner_->get_node_base_interface());
  executor_->add_node(controller_->get_node_base_interface());

  spin_thread_ = std::thread([this]() {executor_->spin();});
}

CostmapManager::~CostmapManager()
{
  if (executor_) {executor_->cancel();}
  if (spin_thread_.joinable()) {spin_thread_.join();}
  executor_.reset();
  controller_.reset();
  planner_.reset();
  costmap_.reset();   // costmap poslednji
}

}  // namespace zemo_nav2

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(zemo_nav2::CostmapManager)