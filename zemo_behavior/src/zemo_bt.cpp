#include <filesystem>
#include <chrono>
#include <string>
#include <vector>
#include <algorithm>
#include <cctype>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "behaviortree_cpp/blackboard.h"

#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "zemo_behavior/add_obstacle_action.hpp"
#include "zemo_behavior/pose_2d.hpp"
#include "zemo_behavior/remove_obstacle_action.hpp"
#include "zemo_behavior/wait_action.hpp"
#include "zemo_behavior/wait_match_start_action.hpp"

//TODO
//#include "zemo_behavior/rotate_action.hpp"
//#include "zemo_behavior/translate_action.hpp"
//#include "zemo_behavior/move_action.hpp"

#ifndef ASSETS_DIR
#define ASSETS_DIR "zemo_behavior/strategies"
#endif

using KeyValueT = diagnostic_msgs::msg::KeyValue;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = rclcpp::Node::make_shared("zemo_behavior");

    auto blackboard = BT::Blackboard::create();

    blackboard->set("node", node);

    auto blackboard_subscription = node->create_subscription<KeyValueT>(
    "/shared_blackboard",
    rclcpp::SystemDefaultsQoS().reliable().transient_local(),
    [blackboard, node](const KeyValueT::SharedPtr msg)
    {
        blackboard->set(msg->key, msg->value);

        RCLCPP_INFO(node->get_logger(), "Set new key %s and value %s", msg->key.c_str(), msg->value.c_str());
    });

    std::string name = node->get_namespace();

    if (!name.empty() && name.front() == '/')
        name.erase(0, 1);

    blackboard->set("namespace", name);

    node->declare_parameter<std::string>("strategy", "strategy");

    auto strategy = node->get_parameter("strategy").as_string();
    
    std::transform( strategy.begin(), strategy.end(), strategy.begin(),
    [](unsigned char c) 
    {
        return std::tolower(c);
    });

    auto tree_file_path = (std::filesystem::path(ASSETS_DIR) / strategy).replace_extension(".xml");

    node->declare_parameter<std::string>("table", "");

    auto table = node->get_parameter("table").as_string();

    blackboard->set("table", table);

    node->declare_parameter<std::vector<std::string>>("predefined_tables", std::vector<std::string>{});

    auto predefined_tables = node->get_parameter("predefined_tables").as_string_array();

    blackboard->set("predefined_tables", predefined_tables);

    BT::BehaviorTreeFactory factory;

    BT::Tree tree = factory.createTreeFromFile(tree_file_path.string(), blackboard);

    BT::StdCoutLogger logger_cout(tree);

    bool finish = false;

    while (!finish && rclcpp::ok())
    {
        rclcpp::spin_some(node);

        finish = tree.tickOnce() == BT::NodeStatus::SUCCESS;

        tree.sleep(std::chrono::milliseconds(20));
    }

    rclcpp::shutdown();

    return 0;
}

