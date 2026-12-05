#ifndef ZEMO_BEHAVIOR__ROTATE_ACTION_HPP_
#define ZEMO_BEHAVIOR__ROTATE_ACTION_HPP_
#include <string>
#include <sstream>
#include <iostream>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "zemo_behavior/bt_action_node.hpp"
#include "zemo_behavior/pose_2d.hpp"
#include "zemo_msgs/action/move.hpp"
#include "zemo_msgs/msg/move_command.hpp"
namespace zemo_behavior
{
    class RotateAction : public BT::RosActionNode<zemo_msgs::action::Move>
    {
        public:
        RotateAction(const std::string &name, const NodeConfig &conf, const ActionNodeParams &params,
                 typename std::shared_ptr<ActionClient> action_client)
        : RosActionNode<zemo_msgs::action::Move>(name, conf, params, action_client)
        {
        }

        static BT::PortsList providedPorts()
        {
            return 
            {
                BT::InputPort<double>("angle"),
                BT::InputPort<double>("angular_velocity"),
                BT::InputPort<double>("angular_acceleration"),
                BT::InputPort<std::string>("frame_id"),
                BT::InputPort<bool>("ignore_obstacles"),
                BT::OutputPort<int>("error")
            };
        }

        bool setGoal(Goal& goal) override
        {
            double yaw_deg;

            getInput<double>("angle", yaw_deg);
            getInput<std::string>("frame_id", goal.header.frame_id);
            getInput<bool>("ignore_obstacles", goal.ignore_obstacles);
            getInput<double>("angular_velocity", goal.angular_properties.max_velocity);
            getInput<double>("angular_acceleration", goal.angular_properties.max_acceleration);
            goal.target.theta = yaw_deg * M_PI / 180.0;
            goal.target.x = 0.0;
            goal.target.y = 0.0;

            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "RotateAction: setGoal");
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angle: %lf", goal.target.theta);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   frame_id: %d", goal.header.frame_id);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angular_velocity: %lf", goal.angular_properties.max_velocity);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angular_acceleration: %lf", goal.angular_properties.max_acceleration);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   ignore_obstacles: %d", goal.ignore_obstacles);

            goal.mode = zemo_msgs::msg::MoveCommand::MODE_ROTATE_AT_GOAL;

            return true;
        }

        BT::NodeStatus onResultReceived(const WrappedResult& wr) override
        {
            RCLCPP_DEBUG(node_->get_logger(), "%s: onResultReceived %d", name().c_str(), wr.result->error);

            setOutput<int>("error", wr.result->error);

            return wr.result->error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
        }
        private:
            static constexpr const char* LOGGER = "zemo_behavior_rotate_action";
    };
}

#endif