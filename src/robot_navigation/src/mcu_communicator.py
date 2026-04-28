#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import serial
import serial.tools.list_ports
import struct
import os
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class MCUCommunicator:
    def __init__(self):
        rospy.init_node('mcu_communicator')
        
        self.port_param = rospy.get_param('~port', '/dev/mcu')
        self.baudrate = rospy.get_param('~baudrate', 115200)
        self.cmd_vel_topic = rospy.get_param('~cmd_vel_topic', '/cmd_vel')
        self.teleop_cmd_vel_topic = rospy.get_param('~teleop_cmd_vel_topic', '/cmd_vel_teleop')
        self.teleop_timeout = rospy.get_param('~teleop_timeout', 4.0)
        self.lidar_ctrl_topic = rospy.get_param('~lidar_ctrl_topic', '/lidar_ctrl')
        self.max_linear_speed = rospy.get_param('~max_linear_speed', 2.0)
        self.max_angular_speed = rospy.get_param('~max_angular_speed', 4.0)
        self.linear_accel_limit = rospy.get_param('~linear_accel_limit', 5.0)
        self.angular_accel_limit = rospy.get_param('~angular_accel_limit', 0.03)
        self.allow_lateral_motion = rospy.get_param('~allow_lateral_motion', False)
        self.cmd_timeout = rospy.get_param('~cmd_timeout', 0.4)
        self.lidar_ctrl = 0  # 默认雷达停止状态(1:开, 0:关)
        self.serial_port = None
        self.port = self.resolve_port(self.port_param)
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.last_wz = 0.0
        self.last_cmd_time = rospy.Time.now()
        self.last_teleop_time = rospy.Time(0)
        
        if self.port:
            try:
                self.serial_port = serial.Serial(self.port, self.baudrate, timeout=0.5)
                rospy.loginfo(f"==============> 成功自动连接并打开串口 {self.port}，波特率 {self.baudrate} <==============")
            except Exception as e:
                rospy.logerr(f"尝试打开自动检测到的串口 {self.port} 时失败: {e}")
        else:
            rospy.logerr("==============> 未检测到任何可用的底层单片机串口设备(ttyUSB/ttyACM)！ <==============")

        # 订阅 move_base 发出的经过重新映射后的速度话题
        self.sub_cmd_vel = rospy.Subscriber(self.cmd_vel_topic, Twist, self.cmd_vel_cb)
        self.sub_teleop_cmd_vel = rospy.Subscriber(self.teleop_cmd_vel_topic, Twist, self.teleop_cmd_vel_cb)
        # 添加雷达启停控制的话题订阅，供你从其他节点控制雷达
        self.sub_lidar_ctrl = rospy.Subscriber(self.lidar_ctrl_topic, Bool, self.lidar_ctrl_cb)
        self.watchdog_timer = rospy.Timer(rospy.Duration(0.05), self.watchdog_cb)

    def resolve_port(self, configured_port):
        if configured_port and configured_port.lower() != 'auto':
            if os.path.exists(configured_port):
                rospy.loginfo(f"优先使用配置串口: {configured_port}")
                return configured_port
            rospy.logwarn(f"配置串口不存在: {configured_port}，将回退到自动识别")
        return self.auto_detect_port()

    def auto_detect_port(self):
        # 获取所有可用的串口设备列表
        ports = serial.tools.list_ports.comports()
        
        # 第一优先级：精确寻找包含 CH340 特征的设备 (CH340的常见VID为1A86)
        for p in ports:
            info = (p.description + (p.hwid if p.hwid else "")).upper()
            if 'CH340' in info or '1A86' in info:
                rospy.loginfo(f"精确识别到 CH340 设备: {p.device} ({p.description})")
                return p.device
                
        # 第二优先级：如果没能通过文本或ID匹配到CH340，退回到一般的 USB 转串口
        for p in ports:
            if 'USB' in p.device or 'ACM' in p.device:
                rospy.loginfo(f"未能精确匹配 CH340 标签，使用备选连接端口: {p.device} ({p.description})")
                return p.device
                
        return None

    def lidar_ctrl_cb(self, msg):
        self.lidar_ctrl = 100 if msg.data else 0

    @staticmethod
    def clamp(value, min_value, max_value):
        return max(min_value, min(max_value, value))

    @staticmethod
    def limit_rate(target, current, max_delta):
        if target > current + max_delta:
            return current + max_delta
        if target < current - max_delta:
            return current - max_delta
        return target

    def send_velocity(self, linear_vx, linear_vy, angular_wz):
        header = 0x75
        data_packet = struct.pack('<B3fB', header, linear_vx, linear_vy, angular_wz, self.lidar_ctrl)
        hex_str = ' '.join([f"{b:02X}" for b in data_packet])

        if self.serial_port and self.serial_port.is_open:
            try:
                self.serial_port.write(data_packet)
                if linear_vx == 0.0 and linear_vy == 0.0 and angular_wz == 0.0:
                    rospy.loginfo_throttle(1.0, f"发送(静止) -> Hex: [{hex_str}] | Vx:{linear_vx:.2f} Vy:{linear_vy:.2f} Wz:{angular_wz:.2f} 雷达:{self.lidar_ctrl}")
                else:
                    rospy.loginfo(f"发送(运动) -> Hex: [{hex_str}] | Vx:{linear_vx:.2f} Vy:{linear_vy:.2f} Wz:{angular_wz:.2f} 雷达:{self.lidar_ctrl}")
            except Exception as e:
                rospy.logerr(f"串口发送失败: {e}")
        else:
            rospy.logwarn_throttle(1.0, f"(串口未连接) 收到指令 -> Hex: [{hex_str}] | Vx:{linear_vx:.2f} Vy:{linear_vy:.2f} Wz:{angular_wz:.2f} 雷达:{self.lidar_ctrl}")

    def ramp_velocity(self, target_vx, target_vy, target_wz, dt):
        linear_vx = target_vx
        linear_vy = target_vy
        angular_wz = target_wz
        self.last_vx = linear_vx
        self.last_vy = linear_vy
        self.last_wz = angular_wz
        return linear_vx, linear_vy, angular_wz

    def watchdog_cb(self, _event):
        now = rospy.Time.now()
        if (now - self.last_cmd_time).to_sec() <= self.cmd_timeout:
            return
        linear_vx, linear_vy, angular_wz = self.ramp_velocity(0.0, 0.0, 0.0, 0.05)
        if abs(linear_vx) < 1e-4 and abs(linear_vy) < 1e-4 and abs(angular_wz) < 1e-4:
            linear_vx = 0.0
            linear_vy = 0.0
            angular_wz = 0.0
        self.send_velocity(linear_vx, linear_vy, angular_wz)

    def teleop_active(self, now):
        return (now - self.last_teleop_time).to_sec() <= self.teleop_timeout

    def process_cmd_vel(self, msg, now):
        dt = (now - self.last_cmd_time).to_sec()
        if dt <= 0.0 or dt > 0.5:
            dt = 0.1
        self.last_cmd_time = now

        target_vx = self.clamp(msg.linear.x, -self.max_linear_speed, self.max_linear_speed)
        if self.allow_lateral_motion:
            target_vy = self.clamp(msg.linear.y, -self.max_linear_speed, self.max_linear_speed)
        else:
            target_vy = 0.0

        # 如果你的自转方向也刚好偏离（发正角速度车却向右转），也可以对角速度取反： -msg.angular.z
        target_wz = self.clamp(msg.angular.z, -self.max_angular_speed, self.max_angular_speed)

        linear_vx, linear_vy, angular_wz = self.ramp_velocity(target_vx, target_vy, target_wz, dt)
        self.send_velocity(linear_vx, linear_vy, angular_wz)

    def cmd_vel_cb(self, msg):
        now = rospy.Time.now()
        if self.teleop_active(now):
            return
        self.process_cmd_vel(msg, now)

    def teleop_cmd_vel_cb(self, msg):
        now = rospy.Time.now()
        self.last_teleop_time = now
        self.process_cmd_vel(msg, now)

if __name__ == '__main__':
    try:
        node = MCUCommunicator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
