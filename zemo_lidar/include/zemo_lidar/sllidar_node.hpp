#ifndef SLLIDAR_NODE_HPP_
#define SLLIDAR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/empty.hpp>
#include "sl_lidar.h"
#include "math.h"

#include <signal.h>

#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif

#define DEG2RAD(x) ((x) * M_PI / 180.0)

using namespace sl;

class SLlidarNode : public rclcpp::Node
{
  public:
    SLlidarNode() : Node("sllidar_node") {
        scan_pub = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    }

    int work_loop();

  private:    
    inline static float getAngle(const sl_lidar_response_measurement_node_hq_t& node) {
        return node.angle_z_q14 * 90.f / 16384.f;
    }

    void init_param();
    bool getSLLIDARDeviceInfo(ILidarDriver* drv);
    bool checkSLLIDARHealth(ILidarDriver * drv);

    bool stop_motor(const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res);
    bool start_motor(const std::shared_ptr<std_srvs::srv::Empty::Request> req, std::shared_ptr<std_srvs::srv::Empty::Response> res);

    void publish_scan(rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr& pub,
                  sl_lidar_response_measurement_node_hq_t *nodes,
                  size_t node_count, rclcpp::Time start,
                  double scan_time, bool inverted,
                  float angle_min, float angle_max,
                  float max_distance,
                  std::string frame_id);


    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr start_motor_service;
    rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_motor_service;

    std::string channel_type;
    std::string serial_port;
    int serial_baudrate = 115200;
    std::string frame_id;

    bool inverted = false;
    bool angle_compensate = true;
    float max_distance = 8.0;

    size_t angle_compensate_multiple = 1;   // it stand of angle compensate at per 1 degree
    std::string scan_mode;
    float scan_frequency;

    ILidarDriver* drv;    
};

#endif