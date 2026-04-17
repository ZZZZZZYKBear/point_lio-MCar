#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rospy
import tf2_ros
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry


class CmdVelOdomPublisher:
    def __init__(self):
        rospy.init_node("cmdvel_odom_publisher")

        self.cmd_vel_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel_nav")
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.publish_tf = rospy.get_param("~publish_tf", True)
        self.rate_hz = float(rospy.get_param("~rate", 30.0))
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.5))

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.last_time = rospy.Time.now()
        self.last_cmd_time = rospy.Time(0)

        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=20)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster() if self.publish_tf else None

        rospy.Subscriber(self.cmd_vel_topic, Twist, self.cmd_vel_cb, queue_size=20)

    def cmd_vel_cb(self, msg):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z
        self.last_cmd_time = rospy.Time.now()

    @staticmethod
    def yaw_to_quaternion(yaw):
        half = yaw * 0.5
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(half)
        q.w = math.cos(half)
        return q

    def spin(self):
        rate = rospy.Rate(self.rate_hz)

        while not rospy.is_shutdown():
            now = rospy.Time.now()
            dt = (now - self.last_time).to_sec()
            self.last_time = now

            if dt < 0.0:
                dt = 0.0

            if self.last_cmd_time.to_sec() == 0.0 or (now - self.last_cmd_time).to_sec() > self.cmd_timeout:
                vx = 0.0
                vy = 0.0
                wz = 0.0
            else:
                vx = self.vx
                vy = self.vy
                wz = self.wz

            cos_yaw = math.cos(self.yaw)
            sin_yaw = math.sin(self.yaw)

            # Integrate body-frame velocity into odom frame.
            self.x += (vx * cos_yaw - vy * sin_yaw) * dt
            self.y += (vx * sin_yaw + vy * cos_yaw) * dt
            self.yaw += wz * dt

            q = self.yaw_to_quaternion(self.yaw)

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame

            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.position.z = 0.0
            odom.pose.pose.orientation = q

            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = wz

            odom.pose.covariance[0] = 0.05
            odom.pose.covariance[7] = 0.05
            odom.pose.covariance[35] = 0.10
            odom.twist.covariance[0] = 0.10
            odom.twist.covariance[7] = 0.10
            odom.twist.covariance[35] = 0.20

            self.odom_pub.publish(odom)

            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = now
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = self.x
                t.transform.translation.y = self.y
                t.transform.translation.z = 0.0
                t.transform.rotation = q
                self.tf_broadcaster.sendTransform(t)

            rate.sleep()


if __name__ == "__main__":
    try:
        node = CmdVelOdomPublisher()
        node.spin()
    except rospy.ROSInterruptException:
        pass
