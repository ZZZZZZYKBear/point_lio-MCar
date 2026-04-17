# xirui_nav_pkg

ROS1 导航配置包（AMCL + move_base + DWA）。

## 功能说明

- 使用 map_server 加载地图。
- 使用 AMCL 做激光定位，扫描话题默认 `/scan`。
- 使用 move_base + DWA 进行全局/局部规划。
- 无里程计 TF 时，可启用静态 `odom -> base_link`。
- 控制指令默认发布到 `/cmd_vel`，可通过参数修改。

## 快速启动

```bash
cd ~/nav_workspace/nav_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
roslaunch xirui_nav_pkg nav.launch
```

## 常用参数

- `map_file`: 地图 yaml 路径。
- `scan_topic`: 激光话题，默认 `/scan`。
- `cmd_vel_topic`: 控制输出话题，默认 `/cmd_vel`。
- `odom_topic`: DWA 使用的里程计话题，默认 `/odom`。
- `base_frame`: 机器人基座坐标系，默认 `base_link`。
- `odom_frame`: 里程计坐标系，默认 `odom`。
- `global_frame`: 全局坐标系，默认 `map`。
- `local_costmap_frame`: 局部代价地图坐标系，默认 `map`。
- `publish_static_odom_tf`: 是否发布静态 odom->base_link，默认 `true`。

## 示例

```bash
roslaunch xirui_nav_pkg nav.launch \
  scan_topic:=/scan \
  cmd_vel_topic:=/your_robot/cmd_vel \
  base_frame:=base_Link \
  publish_static_odom_tf:=true
```
