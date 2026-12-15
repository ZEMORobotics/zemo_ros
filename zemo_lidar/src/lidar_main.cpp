#include "zemo_lidar/sllidar_node.hpp"
#include <signal.h>

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);  

    auto sllidar_node = std::make_shared<SLlidarNode>();
    int ret = sllidar_node->work_loop();

    rclcpp::shutdown();
    return ret;
}