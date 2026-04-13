#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import serial
from geometry_msgs.msg import Twist

class MCUCommunicator:
    def __init__(self):
        rospy.init_node('mcu_communicator')
        
        # 串口配置，根据你的单片机实际挂载的端口(如/dev/ttyUSB0)和波特率修改！
        self.port = rospy.get_param('~port', '/dev/ttyUSB0')
        self.baudrate = rospy.get_param('~baudrate', 115200)
        
        try:
            self.serial_port = serial.Serial(self.port, self.baudrate, timeout=0.5)
            rospy.loginfo(f"成功打开串口 {self.port}，波特率 {self.baudrate}")
        except Exception as e:
            rospy.logerr(f"打开串口失败: {e}")
            self.serial_port = None

        # 订阅 move_base 发出的经过重新映射后的速度话题
        self.sub_cmd_vel = rospy.Subscriber('/cmd_vel_nav', Twist, self.cmd_vel_cb)

    def cmd_vel_cb(self, msg):
        linear_vx = msg.linear.x
        linear_vy = msg.linear.y
        angular_wz = msg.angular.z
        
        # 格式化你想发送给单片机的数据
        # 这里是一个简单的示范格式： Vx:线速度X,Vy:线速度Y,Wz:角速度\r\n 
        data_str = f"Vx:{linear_vx:.3f},Vy:{linear_vy:.3f},Wz:{angular_wz:.3f}\r\n"
        
        if self.serial_port and self.serial_port.is_open:
            try:
                self.serial_port.write(data_str.encode('utf-8'))
                # rospy.loginfo(f"发送数据: {data_str.strip()}")
            except Exception as e:
                rospy.logerr(f"串口发送失败: {e}")

if __name__ == '__main__':
    try:
        MCUCommunicator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
