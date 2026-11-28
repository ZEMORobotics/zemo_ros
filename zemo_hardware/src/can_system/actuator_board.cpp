#include "zemo_hardware/can_system/actuator_board.hpp"

namespace zemo_hardware
{
    bool ActuatorBoard::init(const rclcpp::Node::SharedPtr& node)
    {
        auto qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable().transient_local();
        pump_sub_ = node->create_subscription<pump_msg>(PUMP_TOPIC, qos, 
            std::bind(&ActuatorBoard::pump_callback, this, std::placeholders::_1));
            
        return !pump_sub_;
    }

    can_frame ActuatorBoard::generate_deactivate_msgs()
    {
        can_frame msg;
        msg.can_dlc = 4;
        can_protocol::pack_u32(msg.data, 0U);
        prev_pumps_cmd_ = 0U;
        return msg;
    }

    std::optional<can_frame> ActuatorBoard::control_write()
    {
        {
            std::lock_guard<std::mutex> lock(read_mutex_);
            pumps_cmd_ = pumps_buffer_;
        }

        if (pumps_cmd_ != prev_pumps_cmd_) {
            prev_pumps_cmd_ = pumps_cmd_;
            can_frame msg{};
            can_protocol::pack_u32(msg.data, pumps_cmd_);
            return msg;
        }
        else {
            return std::nullopt;
        }
    }

    void ActuatorBoard::pump_callback(const pump_msg msg)
    {
        std::lock_guard<std::mutex> lock(read_mutex_);
        if (msg.pump_state) {
                pumps_buffer_ |= (1U << msg.pump_id);
            }
            else {
                pumps_buffer_ &= ~(1U << msg.pump_id);
            }
    }
   
} // namespace zemo_hardware