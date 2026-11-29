#ifndef ZEMO_BEHAVIOR__WAIT_MATCH_START_ACTION_HPP_
#define ZEMO_BEHAVIOR__WAIT_MATCH_START_ACTION_HPP_

#include <string>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int8.hpp"

namespace zemo_behavior
{
    class WaitMatchStartAction : public BT::ActionNodeBase
    {
        public:
            WaitMatchStartAction(const std::string &name, const BT::NodeConfiguration &config_)
            : BT::ActionNodeBase(name, config_)
            {
                node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

                match_start_sub_ = node_->create_subscription<std_msgs::msg::Int8>(
                    "/match_start_status", rclcpp::SystemDefaultsQoS().reliable().transient_local(),
                    std::bind(&WaitMatchStartAction::matchStartCallback, this, std::placeholders::_1));
            }

            WaitMatchStartAction() = delete;

            BT::NodeStatus tick() override;

            static BT::PortsList providedPorts()
            {
                return 
                {
                    BT::InputPort<int>("state"),
                };
            }

            void halt() override
            {
                halted_ = true;
                BT::ActionNodeBase::halt();
            }

        private:
            void matchStartCallback(std_msgs::msg::Int8::SharedPtr msg) { match_start_state_ = msg->data; }

            rclcpp::Node::SharedPtr node_;
            rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr match_start_sub_;
            int match_start_state_;
            bool halted_{false};

            BT::NodeStatus WaitMatchStartAction::tick()
            {
                int desired_state;
                getInput("state", desired_state);

                if (halted_)
                    return BT::NodeStatus::FAILURE;

                if (match_start_state_ == desired_state)
                    return BT::NodeStatus::SUCCESS;

                //rclcpp::spin_some(node_);

                return BT::NodeStatus::RUNNING;
            }
    };

}

#endif