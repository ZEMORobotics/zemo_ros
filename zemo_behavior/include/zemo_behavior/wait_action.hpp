#ifndef ZEMO_BEHAVIOR__WAIT_ACTION_HPP_
#define ZEMO_BEHAVIOR__WAIT_ACTION_HPP_

#include <iostream>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"

namespace zemo_behavior
{
    class WaitAction : public BT::ActionNodeBase
    {
        public:
            WaitAction(const std::string &name, const BT::NodeConfiguration &config_)
        : BT::ActionNodeBase(name, config_), started_(false), halted_(false)
        {
            node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        }

            WaitAction() = delete;

            BT::NodeStatus tick() override;

            static BT::PortsList providedPorts()
            {
                return 
                {
                    BT::InputPort<double>("duration")
                };
            }

            void halt() override
            {
                halted_ = true;
            }
        private:
            rclcpp::Node::SharedPtr node_;
            double duration_;
            bool started_;
            bool halted_;
            rclcpp::Time start_time_;
    };

    BT::NodeStatus WaitAction::tick()
    {
        getInput("duration", duration_);
        if (!started_)
        {
            started_ = true;
            start_time_ = node_->get_clock()->now();
        }

        if (halted_)
        {
            started_ = false;
            halted_ = false;
            return BT::NodeStatus::FAILURE;
        }

        if ((node_->get_clock()->now() - start_time_).seconds() >= duration_)
        {
            started_ = false;
            halted_ = false;
            return BT::NodeStatus::SUCCESS;
        }
        
        //rclcpp::spin_some(node_);

        return BT::NodeStatus::RUNNING;
    }
}

#endif