#!/usr/bin/env python3
import rospy
from nav_msgs.msg import Odometry
import tf.transformations as tf_trans

class OdomConverter:
    def __init__(self):
        rospy.init_node('odom_converter')
        self.pub = rospy.Publisher('/base_odom', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/Odometry', Odometry, self.odom_cb)
        
    def odom_cb(self, msg):
        new_msg = Odometry()
        new_msg.header = msg.header
        new_msg.header.frame_id = "odom" # 强制与TEB需求的frame对其
        new_msg.child_frame_id = "base_link"
        
        # 旋转Pose: aft_mapped -> base_link 是 Z轴旋转 +90 度 (1.5707963)
        # 用四元数乘法来叠加旋转
        q_orig = [msg.pose.pose.orientation.x, 
                  msg.pose.pose.orientation.y, 
                  msg.pose.pose.orientation.z, 
                  msg.pose.pose.orientation.w]
        # YAW = +1.5707963 四元数
        q_rot = tf_trans.quaternion_from_euler(0, 0, 1.5707963)
        q_new = tf_trans.quaternion_multiply(q_orig, q_rot)
        
        new_msg.pose.pose.position = msg.pose.pose.position
        new_msg.pose.pose.orientation.x = q_new[0]
        new_msg.pose.pose.orientation.y = q_new[1]
        new_msg.pose.pose.orientation.z = q_new[2]
        new_msg.pose.pose.orientation.w = q_new[3]
        
        # Point-LIO twist is in aft_mapped frame. 
        # base_link is rotated +90 degrees relative to aft_mapped.
        new_msg.twist.twist.linear.x = msg.twist.twist.linear.y
        new_msg.twist.twist.linear.y = -msg.twist.twist.linear.x
        new_msg.twist.twist.linear.z = msg.twist.twist.linear.z
        
        new_msg.twist.twist.angular.x = msg.twist.twist.angular.y
        new_msg.twist.twist.angular.y = -msg.twist.twist.angular.x
        new_msg.twist.twist.angular.z = msg.twist.twist.angular.z
        
        self.pub.publish(new_msg)

if __name__ == '__main__':
    try:
        OdomConverter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
