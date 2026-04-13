#!/usr/bin/env python3
import rospy
import tf2_ros
import tf.transformations as tf_trans
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

class InitialPoseTFBroadcaster:
    def __init__(self):
        rospy.init_node('initial_pose_tf_broadcaster')
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.transform = TransformStamped()
        self.transform.header.frame_id = "map"
        self.transform.child_frame_id = "camera_init"
        self.transform.transform.rotation.w = 1.0

        self.sub = rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, self.pose_cb)

        rate = rospy.Rate(50.0)
        while not rospy.is_shutdown():
            self.transform.header.stamp = rospy.Time.now()
            self.tf_broadcaster.sendTransform(self.transform)
            rate.sleep()

    def pose_cb(self, msg):
        rospy.loginfo("Received initial pose! Recalculating map -> camera_init offset...")
        try:
            # We want the robot's base_link to be exactly at the clicked pose (msg.pose.pose)
            # The current TF tree is: map -> camera_init -> odom -> aft_mapped -> base_link
            # So we lookup camera_init -> base_link
            cam_to_base = self.tf_buffer.lookup_transform("camera_init", "base_link", rospy.Time(0), rospy.Duration(1.0))
            
            # 1. Convert camera_init -> base_link to a 4x4 matrix
            trans_cb = [cam_to_base.transform.translation.x, cam_to_base.transform.translation.y, cam_to_base.transform.translation.z]
            rot_cb = [cam_to_base.transform.rotation.x, cam_to_base.transform.rotation.y, cam_to_base.transform.rotation.z, cam_to_base.transform.rotation.w]
            mat_cb = tf_trans.concatenate_matrices(tf_trans.translation_matrix(trans_cb), tf_trans.quaternion_matrix(rot_cb))
            
            # Inverse of mat_cb
            mat_bc = tf_trans.inverse_matrix(mat_cb)
            
            # 2. Convert clicked pose (map -> base_link target) to a 4x4 matrix
            trans_mb = [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z]
            rot_mb = [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]
            mat_mb = tf_trans.concatenate_matrices(tf_trans.translation_matrix(trans_mb), tf_trans.quaternion_matrix(rot_mb))
            
            # 3. Calculate new map -> camera_init
            # T_map_cam = T_map_base * T_base_cam = mat_mb * mat_bc
            mat_mc = np.dot(mat_mb, mat_bc)
            
            trans_mc = tf_trans.translation_from_matrix(mat_mc)
            rot_mc = tf_trans.quaternion_from_matrix(mat_mc)
            
            self.transform.transform.translation.x = trans_mc[0]
            self.transform.transform.translation.y = trans_mc[1]
            self.transform.transform.translation.z = 0.0 # Force 2D map plan
            
            self.transform.transform.rotation.x = rot_mc[0]
            self.transform.transform.rotation.y = rot_mc[1]
            self.transform.transform.rotation.z = rot_mc[2]
            self.transform.transform.rotation.w = rot_mc[3]
            
            rospy.loginfo("Successfully updated map -> camera_init transform.")
            
        except Exception as e:
            rospy.logerr("TF Error when calculating Pose Estimate: %s" % e)

if __name__ == '__main__':
    try:
        InitialPoseTFBroadcaster()
    except rospy.ROSInterruptException:
        pass
