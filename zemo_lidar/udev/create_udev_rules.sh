#!/bin/bash

set -e

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" &> /dev/null && pwd)

echo "Installing LiDAR udev rules..."

sudo cp "${SCRIPT_DIR}/rplidar.rules" /etc/udev/rules.d/99-zemo-lidar.rules

sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty

echo "LiDAR udev rules successfully installed."
