#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import sys
import select
import termios
import tty
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

msg = """
========================================
🤖 机器人控制中心 (全向轮模式)
========================================

【4向移动控制 (WASD)】:
     W (前)
A (左) S (后) D (右)

【旋转控制 (QE)】:
     Q (左转/逆时针)
     E (右转/顺时针)

【激光雷达控制】:
     T : 启动 / 停止 (默认为停止)

任何其他键 : 停止
CTRL-C : 退出
========================================
"""

# 映射字典 (线性x, 线性y, 角速度z)
moveBindings = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 1.0, 0.0),
    'd': (0.0, -1.0, 0.0),
    'q': (0.0, 0.0, 1.0),   # 逆时针(左转)
    'e': (0.0, 0.0, -1.0),  # 顺时针(右转)
}

def getKey(settings):
    tty.setraw(sys.stdin.fileno())
    # 0.1秒超时，如果没有按键按下返回空字符串
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    rospy.init_node('keyboard_teleop')
    cmd_vel_topic = rospy.get_param('~cmd_vel_topic', '/cmd_vel')
    lidar_ctrl_topic = rospy.get_param('~lidar_ctrl_topic', '/lidar_ctrl')
    pub_vel = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
    pub_lidar = rospy.Publisher(lidar_ctrl_topic, Bool, queue_size=1)

    speed = 0.5  # 默认线速度 0.5 m/s
    turn = 1.0   # 默认角速度 1.0 rad/s
    
    lidar_status = False  # 雷达默认关闭

    # 保存终端当前设置
    settings = termios.tcgetattr(sys.stdin)
    
    x = 0
    y = 0
    th = 0
    keep_alive = 0
    was_active = False
    
    print(msg)
    # 初始化发布雷达停止
    pub_lidar.publish(Bool(data=lidar_status))
    
    try:
        while not rospy.is_shutdown():
            key = getKey(settings)
            key_lower = key.lower() if key else ''
            
            # 按键匹配判断
            if key_lower in moveBindings.keys():
                x = moveBindings[key_lower][0]
                y = moveBindings[key_lower][1]
                th = moveBindings[key_lower][2]
                keep_alive = 5  # 维持0.5秒(防重复按键延迟)
            elif key_lower == 't':
                lidar_status = not lidar_status
                pub_lidar.publish(Bool(data=lidar_status))
                print(f"\r当前雷达状态: {'[开启]' if lidar_status else '[停止]'}")
                x = 0
                y = 0
                th = 0
                keep_alive = 0
            elif key == '\x03': # CTRL+C退出
                break
            elif key != '':
                # 按下其他无效键直接急刹车
                x = 0
                y = 0
                th = 0
                keep_alive = 0
            else:
                # 没有按键按下(key == '')，等待超时
                if keep_alive > 0:
                    keep_alive -= 1
                else:
                    x = 0
                    y = 0
                    th = 0

            active_command = x != 0 or y != 0 or th != 0
            should_publish = active_command or was_active or key != ''

            if should_publish:
                twist = Twist()
                twist.linear.x = x * speed
                twist.linear.y = y * speed
                twist.linear.z = 0
                
                twist.angular.x = 0
                twist.angular.y = 0
                twist.angular.z = th * turn
                
                pub_vel.publish(twist)

            was_active = active_command

    except Exception as e:
        print(f"ERROR: {e}")

    finally:
        # 退出前发送零速度停车
        twist = Twist()
        twist.linear.x = 0; twist.linear.y = 0; twist.linear.z = 0
        twist.angular.x = 0; twist.angular.y = 0; twist.angular.z = 0
        pub_vel.publish(twist)
        
        # 恢复终端设置
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

if __name__ == '__main__':
    main()
