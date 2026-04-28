#!/bin/bash

WORKSPACE="/home/nano/slam_ws"
NAV_PACKAGE="xirui_nav_pkg"
ROBOT_NAV_PACKAGE="robot_navigation"

# 根据你的雷达实际型号修改下列参数
LSLIDAR_SERIES="x10"           # cx | ch | x10 | ls
LSLIDAR_MODEL="M10P"           # ch示例: CH64W/CH32A/CX1S3, x10示例: M10/M10P/N10Plus, ls示例: LSS3
LSLIDAR_CONN_MODE="serial"     # ethernet | serial
LSLIDAR_SERIAL_PORT="/dev/lidar"  # udev别名: 雷达串口
LSLIDAR_SERIAL_BAUD="500000"        # M10P 默认串口波特率
MCU_SERIAL_PORT="/dev/mcu"          # udev别名: 下位机串口
MCU_SERIAL_BAUD="115200"
LSLIDAR_DEVICE_IP="192.168.1.200"
LSLIDAR_MSOP_PORT="2368"
LSLIDAR_DIFOP_PORT="2369"
LSLIDAR_CLOUD_TOPIC="/x10/lslidar_point_cloud"
LSLIDAR_FRAME="laser_link"
LSLIDAR_SCAN_TOPIC="/x10/scan"
CMD_VEL_TOPIC="/cmd_vel"
NAV_MAP_FILE="${WORKSPACE}/src/${NAV_PACKAGE}/maps/map.yaml"
PUBLISH_STATIC_ODOM_TF="false"        # 无动态里程计时，使用静态 odom->base_link TF
USE_POINTCLOUD_TO_LASERSCAN="false"  # 2D雷达(M10P)建议false；3D点云转2D时设为true

REQUIRED_FILES=(
    "${WORKSPACE}/src/${NAV_PACKAGE}/launch/nav.launch"
    "${WORKSPACE}/src/${ROBOT_NAV_PACKAGE}/src/keyboard_teleop.py"
    "${WORKSPACE}/src/${ROBOT_NAV_PACKAGE}/src/mcu_communicator.py"
    "${NAV_MAP_FILE}"
)

for required_file in "${REQUIRED_FILES[@]}"; do
    if [[ ! -f "${required_file}" ]]; then
        echo "启动失败：缺少文件 ${required_file}"
        exit 1
    fi
done

NAV_LAUNCH_CMD="roslaunch ${NAV_PACKAGE} nav.launch map_file:=${NAV_MAP_FILE} scan_topic:=${LSLIDAR_SCAN_TOPIC} cmd_vel_topic:=${CMD_VEL_TOPIC} odom_topic:=/odom base_frame:=base_link odom_frame:=odom global_frame:=map local_costmap_frame:=odom publish_static_odom_tf:=${PUBLISH_STATIC_ODOM_TF}"

echo "正在启动小车导航驱动各个模块..."

# 1. 启动 ROSCORE
gnome-terminal --tab --title="ROSCORE" -- bash -c "\
    source ${WORKSPACE}/devel/setup.bash; \
    echo '启动 ROSCORE...'; \
    roscore; \
    exec bash"

# 2. 启动镭神雷达驱动（按顶部参数配置启动）
gnome-terminal --tab --title="LSLidar_Driver" -- bash -c "\
    source ${WORKSPACE}/devel/setup.bash; \
    echo '启动 lslidar 驱动...'; \
    read -p '直接按回车键(Enter)启动 lslidar 驱动...' var; \
    bash ${WORKSPACE}/start_lslidar_driver.sh ${LSLIDAR_SERIES} ${LSLIDAR_MODEL} ${LSLIDAR_DEVICE_IP} ${LSLIDAR_MSOP_PORT} ${LSLIDAR_DIFOP_PORT} ${LSLIDAR_CONN_MODE} ${LSLIDAR_SERIAL_PORT} ${LSLIDAR_SERIAL_BAUD}; \
    exec bash"

sleep 2

# 3. 启动小车底层控制程序
# 工作空间：/home/nano/slam_ws
gnome-terminal --tab --title="MCU_Control" -- bash -c "\
    source ${WORKSPACE}/devel/setup.bash; \
    echo '启动 小车底层控制程序...'; \
    rosrun ${ROBOT_NAV_PACKAGE} mcu_communicator.py _port:=${MCU_SERIAL_PORT} _baudrate:=${MCU_SERIAL_BAUD} _cmd_vel_topic:=${CMD_VEL_TOPIC} _lidar_ctrl_topic:=/lidar_ctrl; \
    exec bash"

sleep 2

# 4. 启动小车键盘控制程序
# 工作空间：/home/nano/slam_ws
gnome-terminal --tab --title="Keyboard_Teleop" -- bash -c "\
    source ${WORKSPACE}/devel/setup.bash; \
    echo '启动 小车键盘控制程序...'; \
    rosrun ${ROBOT_NAV_PACKAGE} keyboard_teleop.py _cmd_vel_topic:=/cmd_vel_teleop; \
    exec bash"

sleep 2

# 5. 启动激光里程计，发布 odom->base_link TF 和 /odom
gnome-terminal --tab --title="Laser_Odom" -- bash -c "\
    source /home/nano/slam_ws/devel/setup.bash; \
    read -p '直接按回车键(Enter)启动激光里程计...' var; \
    roslaunch laser_scan_matcher test.launch; \
    exec bash"

sleep 2

# 6. 启动导航程序 (xirui_nav_pkg: AMCL + move_base)
# 工作空间：/home/nano/slam_ws
gnome-terminal --tab --title="Navigation" -- bash -c "\
    source ${WORKSPACE}/devel/setup.bash; \
    clear; \
    echo -e '\e[1;32m========== 导航工作空间环境已加载 ==========\e[0m'; \
    echo -e '\e[1;33m当前使用 ${NAV_PACKAGE} 的 AMCL + move_base 启动链路（M10P 直出 /x10/scan）。\e[0m'; \
    echo -e '\e[1;33m您可以按下回车键(Enter)直接启动导航，或者手动复制以下命令并在本终端执行：\e[0m'; \
    echo -e '\e[1;36m${NAV_LAUNCH_CMD}\e[0m'; \
    echo -e '\e[1;33m注意：当前使用 laser_scan_matcher 发布 odom->base_link TF 和 /odom。\e[0m'; \
    echo -e '\e[1;32m============================================\e[0m'; \
    read -p '直接按回车键(Enter)启动运行...' var; \
    ${NAV_LAUNCH_CMD}; \
    exec bash"
    #roslaunch xirui_nav_pkg nav.launch map_file:=/home/nano/slam_ws/src/xirui_nav_pkg/maps/map.yaml scan_topic:=/x10/scan cmd_vel_topic:=/cmd_vel odom_topic:=/odom base_frame:=base_link odom_frame:=odom global_frame:=map local_costmap_frame:=odom publish_static_odom_tf:=true

# pointcloud to laserscan
if [[ "${USE_POINTCLOUD_TO_LASERSCAN}" == "true" ]]; then
    gnome-terminal --tab --title="pointcloud to laserscan" -- bash -c "\
        source /home/nano/slam_ws/devel/setup.bash; \
        read -p '直接按回车键(Enter)启动pointcloud to laserscan 发布baselink->lidarlink...' var; \
        roslaunch pointcloud_to_laserscan points_to_laser.launch; \
        exec bash"
fi



echo "所有终端页已开启！"
