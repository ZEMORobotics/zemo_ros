#ifndef ZEMO_BEHAVIOR__TRANSLATE_ACTION_HPP_
#define ZEMO_BEHAVIOR__TRANSLATE_ACTION_HPP_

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
    class TranslateAction : public BT::RosActionNode<zemo_msgs::action::Move>
    {
        public:
            TranslateAction(const std::string& name, const NodeConfig& conf,
            const ActionNodeParams& params, typename std::shared_ptr<ActionClient> action_client) :
            RosActionNode<zemo_msgs::action::Move>(name, conf, params, action_client)
            {
            }

            static BT::PortsList providedPorts()
            {
                return 
                {
                    BT::InputPort<double>("x"),
                    BT::InputPort<double>("linear_velocity"),
                    BT::InputPort<double>("linear_acceleration"),
                    BT::InputPort<std::string>("frame_id"),
                    BT::InputPort<bool>("ignore_obstacles"),
                    BT::InputPort<bool>("enable_sensors"),
                    BT::InputPort<int>("reversing"),
                    BT::OutputPort<int>("error")
                };
            }

            bool setGoal(Goal &goal) override
            {
                getInput<double>("x", goal.target.x);
                getInput<double>("linear_velocity", goal.linear_properties.max_velocity);
                getInput<double>("linear_acceleration", goal.linear_properties.max_acceleration);
                getInput<std::string>("frame_id", goal.header.frame_id);
                getInput<bool>("ignore_obstacles", goal.ignore_obstacles);
                getInput<bool>("enable_sensors", goal.enable_sensors);

                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "TranslateAction: setGoal");
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   x: %lf", goal.target.x);
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   frame_id: %s", goal.header.frame_id);
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   ignore_obstacles: %d", goal.ignore_obstacles);
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   enable_sensors: %d", goal.enable_sensors);
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   linear_velocity: %lf", goal.linear_properties.max_velocity);
                RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   linear_acceleration: %lf", goal.linear_properties.max_acceleration);

                goal.target.theta = 0.0;

                goal.mode = zemo_msgs::msg::MoveCommand::MODE_TRANSLATE;

                return true;
            }

            BT::NodeStatus onResultReceived(const WrappedResult &wr) override
            {
                RCLCPP_DEBUG(node_->get_logger(), "%s: onResultReceived %d", name().c_str(), wr.result->error);

                setOutput<int>("error", wr.result->error);

                return wr.result->error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
            }

        private:
            static constexpr const char* LOGGER = "zemo_behavior_translate_action";
    };
}

#endif