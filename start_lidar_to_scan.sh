#!/bin/bash
set -e

source /home/nano/slam_ws/devel/setup.bash

CLOUD_TOPIC="${1:-${LSLIDAR_CLOUD_TOPIC:-/x10/lslidar_point_cloud}}"
LIDAR_FRAME="${2:-${LSLIDAR_FRAME:-laser_link}}"
BASE_FRAME="${3:-${LSLIDAR_BASE_FRAME:-base_link}}"
LIDAR_Z="${4:-${LSLIDAR_Z:-0.1}}"

echo "启动 pointcloud_to_laserscan..."
echo "  点云话题: ${CLOUD_TOPIC}"
echo "  雷达坐标: ${LIDAR_FRAME}"

roslaunch pointcloud_to_laserscan points_to_laser.launch \
	cloud_topic:="${CLOUD_TOPIC}" \
	lidar_frame:="${LIDAR_FRAME}" \
	base_frame:="${BASE_FRAME}" \
	lidar_z:="${LIDAR_Z}"
