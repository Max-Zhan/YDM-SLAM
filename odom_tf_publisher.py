#!/usr/bin/env python3
"""
Odom TF Publisher
Subscribes to /odom topic and publishes odom->base_footprint TF transform
"""

import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped

def odom_callback(msg):
    """Callback to publish TF from odom message"""
    br = tf2_ros.TransformBroadcaster()

    t = TransformStamped()
    t.header.stamp = msg.header.stamp
    t.header.frame_id = msg.header.frame_id  # "odom"
    t.child_frame_id = msg.child_frame_id     # "base_footprint"

    t.transform.translation.x = msg.pose.pose.position.x
    t.transform.translation.y = msg.pose.pose.position.y
    t.transform.translation.z = msg.pose.pose.position.z

    t.transform.rotation = msg.pose.pose.orientation

    br.sendTransform(t)

def main():
    rospy.init_node('odom_tf_publisher', anonymous=True)

    rospy.loginfo("Odom TF Publisher started")
    rospy.loginfo("Subscribing to /odom and publishing TF: odom -> base_footprint")

    rospy.Subscriber('/odom', Odometry, odom_callback)

    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
