#!/usr/bin/env python3

import rospy
import actionlib

from geometry_msgs.msg import PoseStamped
from mbf_msgs.msg import MoveBaseAction, MoveBaseGoal


class SimpleGoalToMBF(object):
    def __init__(self):
        self.simple_goal_topic = rospy.get_param("~simple_goal_topic", "/move_base_simple/goal")
        self.action_name = rospy.get_param("~action_name", "/move_base_flex/move_base")
        self.planner = rospy.get_param("~planner", "")
        self.controller = rospy.get_param("~controller", "")
        self.recovery_behaviors = rospy.get_param("~recovery_behaviors", [])

        self.client = actionlib.SimpleActionClient(self.action_name, MoveBaseAction)
        rospy.loginfo("Waiting for MBF action server: %s", self.action_name)
        self.client.wait_for_server()
        rospy.loginfo("Connected to MBF action server: %s", self.action_name)

        self.sub = rospy.Subscriber(self.simple_goal_topic, PoseStamped, self.goal_cb, queue_size=1)
        rospy.loginfo("Bridging %s -> %s", self.simple_goal_topic, self.action_name)

    def goal_cb(self, msg):
        goal = MoveBaseGoal()
        goal.target_pose = msg
        goal.planner = self.planner
        goal.controller = self.controller
        goal.recovery_behaviors = self.recovery_behaviors
        rospy.loginfo(
            "Forwarding goal frame=%s x=%.3f y=%.3f",
            msg.header.frame_id,
            msg.pose.position.x,
            msg.pose.position.y,
        )
        self.client.send_goal(goal)


def main():
    rospy.init_node("simple_goal_to_mbf")
    SimpleGoalToMBF()
    rospy.spin()


if __name__ == "__main__":
    main()
