#ifndef ZEMO_BEHAVIOR__REMOVE_OBSTACLE_ACTION_HPP
#define ZEMO_BEHAVIOR__REMOVE_OBSTACLE_ACTION_HPP

#include <string>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace zemo_behavior
{
    class RemoveObstacleAction : public BT::SyncActionNode
    {
        public:
            RemoveObstacleAction(const std::string &name, const BT::NodeConfiguration &config_)
            : BT::SyncActionNode(name, config_)
            {
                node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
                publisher_ = node_->create_publisher<std_msgs::msg::String>(
                    "remove_obstacle", rclcpp::QoS(1).reliable());
            }

            RemoveObstacleAction() = delete;

            BT::NodeStatus tick() override;

            static BT::PortsList providedPorts()
            {
                return 
                {
                    BT::InputPort<std::string>("label")
                };
            }
        private:
            rclcpp::Node::SharedPtr node_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
            std::string label_;
            std_msgs::msg::String msg_;
    };

    inline BT::NodeStatus RemoveObstacleAction::tick()
    {
        getInput("label", label_);

        msg_.data = label_;

        publisher_->publish(msg_);

        return BT::NodeStatus::SUCCESS;
    }
}

#endif