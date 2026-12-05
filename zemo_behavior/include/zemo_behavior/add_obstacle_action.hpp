#ifndef ZEMO_BEHAVIOR__ADD_OBSTACLE_ACTION_HPP
#define ZEMO_BEHAVIOR__ADD_OBSTACLE_ACTION_HPP

#include <string>
#include "zemo_behavior/pose_2d.hpp"
#include "zemo_msgs/msg/temporal_obstacle.hpp"

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace zemo_behavior
{
    class AddObstacleAction : public BT::SyncActionNode
    {
        public:
            AddObstacleAction(const std::string& name, const BT::NodeConfiguration& config_)
            : BT::SyncActionNode(name, config_)
            {
                node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
                publisher_ = node_->create_publisher<zemo_msgs::msg::TemporalObstacle>(
                    "add_obstacle", rclcpp::QoS(1).reliable());
                polygon_.reserve(100);
            }

            AddObstacleAction() = delete;

            BT::NodeStatus tick() override;

            static BT::PortsList providedPorts()
            {
                return 
                {
                    BT::InputPort<std::string>("label"),
                    BT::InputPort<std::vector<geometry_msgs::msg::Point>>("polygon")
                };
            }

        private:
            rclcpp::Node::SharedPtr node_;
            rclcpp::Publisher<zemo_msgs::msg::TemporalObstacle>::SharedPtr publisher_;
            std::vector<geometry_msgs::msg::Point> polygon_;
            zemo_msgs::msg::TemporalObstacle msg_;
            std::string label_;
    };

    BT::NodeStatus AddObstacleAction::tick()
    {
        getInput("label", label_);
        getInput("polygon", polygon_);

        msg_.label = label_;
        msg_.polygon = polygon_;

        publisher_->publish(msg_);

        return BT::NodeStatus::SUCCESS;
    }

}

#endif