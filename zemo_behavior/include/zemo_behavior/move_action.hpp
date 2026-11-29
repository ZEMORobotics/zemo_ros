#ifndef ZEMO_BEHAVIOR__MOVE_ACTION_HPP_
#define ZEMO_BEHAVIOR__MOVE_ACTION_HPP_

#include <string>
#include <sstream>
#include <iostream>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "mep3_behavior/bt_action_node.hpp"
#include "mep3_behavior/pose_2d.hpp"
#include "mep3_msgs/action/move.hpp"
#include "mep3_msgs/msg/move_command.hpp"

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

                RCLCPP_DEBUG(this->get_logger(), "TranslateAction: setGoal");
                RCLCPP_DEBUG(this->get_logger(), "   x: %lf", goal.target.x);
                RCLCPP_DEBUG(this->get_logger(), "   frame_id: %s", goal.header.frame_id);
                RCLCPP_DEBUG(this->get_logger(), "   ignore_obstacles: %d", goal.ignore_obstacles);
                RCLCPP_DEBUG(this->get_logger(), "   enable_sensors: %d", goal.enable_sensors);
                RCLCPP_DEBUG(this->get_logger(), "   linear_velocity: %lf", goal.linear_properties.max_velocity);
                RCLCPP_DEBUG(this->get_logger(), "   linear_acceleration: %lf", goal.linear_properties.max_acceleration);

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
    };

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

            RCLCPP_DEBUG(this->get_logger(), "RotateAction: setGoal");
            RCLCPP_DEBUG(this->get_logger(), "   angle: %lf", goal.target.theta);
            RCLCPP_DEBUG(this->get_logger(), "   frame_id: %d", goal.header.frame_id);
            RCLCPP_DEBUG(this->get_logger(), "   angular_velocity: %lf", goal.angular_properties.max_velocity);
            RCLCPP_DEBUG(this->get_logger(), "   angular_acceleration: %lf", goal.angular_properties.max_acceleration);
            RCLCPP_DEBUG(this->get_logger(), "   ignore_obstacles: %d", goal.ignore_obstacles);

            goal.mode = zemo_msgs::msg::MoveCommand::MODE_ROTATE_AT_GOAL;

            return true;
        }

        BT::NodeStatus onResultReceived(const WrappedResult& wr) override
        {
            RCLCPP_DEBUG(node_->get_logger(), "%s: onResultReceived %d", name().c_str(), wr.result->error);

            setOutput<int>("error", wr.result->error);

            return wr.result->error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
        }
    };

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
                RCLCPP_ERROR(this->get_logger(), "Invalid goal position '%s': %s", position.c_str(), e.what());
                return false;
            }
            goal.reversing = reversing;

            RCLCPP_DEBUG(this->get_logger(), "RotateAction: setGoal");
            RCLCPP_DEBUG(this->get_logger(), "   x: %lf", goal.target.x);
            RCLCPP_DEBUG(this->get_logger(), "   y: %lf", goal.target.y);
            RCLCPP_DEBUG(this->get_logger(), "   angle: %lf", goal.target.theta);
            RCLCPP_DEBUG(this->get_logger(), "   mode: %d == %d", goal.mode, mode);
            RCLCPP_DEBUG(this->get_logger(), "   frame_id: %s", goal.header.frame_id.c_str());
            RCLCPP_DEBUG(this->get_logger(), "   linear_velocity: %lf", goal.linear_properties.max_velocity);
            RCLCPP_DEBUG(this->get_logger(), "   linear_acceleration: %lf", goal.linear_properties.max_acceleration);
            RCLCPP_DEBUG(this->get_logger(), "   angular_velocity: %lf", goal.angular_properties.max_velocity);
            RCLCPP_DEBUG(this->get_logger(), "   angular_acceleration: %lf", goal.angular_properties.max_acceleration);
            RCLCPP_DEBUG(this->get_logger(), "   ignore_obstacles: %d", goal.ignore_obstacles);
            RCLCPP_DEBUG(this->get_logger(), "   reversing: %d", goal.reversing);

            return true;
        }

        BT::NodeStatus onResultReceived(const WrappedResult &wr) override
        {
            RCLCPP_DEBUG(node_->get_logger(), "%s: onResultReceived %d", name().c_str(), wr.result->error);

            setOutput<int>("error", wr.result->error);

            return wr.result->error ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
        }
    };
}

#endif