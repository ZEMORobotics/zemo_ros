# zemo_lidar

ROS 2 driver for the RPLIDAR A2M8, based on [sllidar_ros2](https://github.com/Slamtec/sllidar_ros2).

- The udev rule creates a persistent symlink at ```/dev/rplidar```.
- `/scan` uses `SensorDataQoS` (Best Effort, Volatile, Keep Last 5). Subscribers requiring *Reliable* QoS are incompatible.

## Launch

```bash
ros2 launch zemo_lidar lidar_launch.py
```
