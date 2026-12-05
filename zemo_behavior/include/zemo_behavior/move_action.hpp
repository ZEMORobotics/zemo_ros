#ifndef ZEMO_BEHAVIOR__MOVE_ACTION_HPP_
#define ZEMO_BEHAVIOR__MOVE_ACTION_HPP_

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
    class MoveAction : public BT::RosActionNode<zemo_msgs::action::Move>
    {
        public:
        MoveAction(const std::string &name, const NodeConfig &conf, const ActionNodeParams &params,
               typename std::shared_ptr<ActionClient> action_client)
        : RosActionNode<zemo_msgs::action::Move>(name, conf, params, action_client)
        {
        }

        static BT::PortsList providedPorts()
        {
            return 
            {
                BT::InputPort<std::string>("goal"),
                BT::InputPort<double>("linear_velocity"),
                BT::InputPort<double>("linear_acceleration"),
                BT::InputPort<double>("angular_velocity"),
                BT::InputPort<double>("angular_acceleration"),
                BT::InputPort<std::string>("frame_id"),
                BT::InputPort<bool>("ignore_obstacles"),
                BT::InputPort<int>("mode"),
                BT::InputPort<int>("reversing"),
                BT::OutputPort<int>("error")
            };
        }

        bool setGoal(Goal& goal) override
        {
            double yaw_deg;
            int mode;
            int reversing;
            std::string position;
            std::string token;

            getInput<std::string>("goal", position);
            getInput<std::string>("frame_id", goal.header.frame_id);
            getInput<bool>("ignore_obstacles", goal.ignore_obstacles);
            getInput<double>("linear_velocity", goal.linear_properties.max_velocity);
            getInput<double>("linear_acceleration", goal.linear_properties.max_acceleration);
            getInput<double>("angular_velocity", goal.angular_properties.max_velocity);
            getInput<double>("angular_acceleration", goal.angular_properties.max_acceleration);
            getInput<int>("mode", mode);
            getInput<int>("reversing", reversing);

            try
            {
                std::istringstream iss(position);
                std::getline(iss, token, ';');
                goal.target.x = std::stod(token);

                std::getline(iss, token, ';');
                goal.target.y = std::stod(token);

                std::getline(iss, token, ';');
                goal.target.theta = std::stod(token) * M_PI / 180.0;
                goal.mode = mode;
            }
            catch(const std::exception& e)
            {
                RCLCPP_ERROR(rclcpp::get_logger(LOGGER), "Invalid goal position '%s': %s", position.c_str(), e.what());
                return false;
            }
            goal.reversing = reversing;

            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "RotateAction: setGoal");
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   x: %lf", goal.target.x);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   y: %lf", goal.target.y);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angle: %lf", goal.target.theta);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   mode: %d == %d", goal.mode, mode);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   frame_id: %s", goal.header.frame_id.c_str());
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   linear_velocity: %lf", goal.linear_properties.max_velocity);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   linear_acceleration: %lf", goal.linear_properties.max_acceleration);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angular_velocity: %lf", goal.angular_properties.max_velocity);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   angular_acceleration: %lf", goal.angular_properties.max_acceleration);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   ignore_obstacles: %d", goal.ignore_obstacles);
            RCLCPP_DEBUG(rclcpp::get_logger(LOGGER), "   reversing: %d", goal.reversing);

            return true;
        }

        BT::NodeStatus onResultReceived(const WrappedResult &wr) override
        {
            RCLCPP_DEBUG(node_->get_logger(), "%s: onResultReceived %d", name().c_str(), wr.result->error);

            setOutput<int>("error", wr.result->error);

            return wr.result->error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
        }
        private:
            static constexpr const char* LOGGER = "zemo_behavior_move_action";
    };
}

#endif