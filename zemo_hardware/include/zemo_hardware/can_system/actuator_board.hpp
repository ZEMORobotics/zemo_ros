#ifndef ACTUATOE_BOARD_HPP
#define ACTUATOE_BOARD_HPP

#include <mutex>
#include "rclcpp/rclcpp.hpp"
#include "zemo_msgs/msg/pump.hpp"
#include "zemo_hardware/can_system/can_protocol.hpp"
// Ros2 gives warnings if this is not used.
#include <optional>

extern "C" {
    #include <linux/can.h>
}

#define PUMP_NUM 32
#define PUMP_TOPIC "actuator_board/pump_cmd"

typedef zemo_msgs::msg::Pump pump_msg;

namespace zemo_hardware{

class ActuatorBoard{

public:
    ActuatorBoard() = default;

    // Disallow copy
    ActuatorBoard(const ActuatorBoard&) = delete;
    ActuatorBoard& operator=(const ActuatorBoard&) = delete;

    bool init(const rclcpp::Node::SharedPtr& node);

    std::optional<can_frame> control_write();
    can_frame generate_deactivate_msgs();

    void pump_callback(const pump_msg msg);
    
private:
    std::mutex read_mutex_;
    uint8_t pumps_buffer_{0};

    uint8_t pumps_cmd_{0};
    uint8_t prev_pumps_cmd_{0};

    rclcpp::Subscription<pump_msg>::SharedPtr pump_sub_;
};

} // namespace zemo_hardware

#endif