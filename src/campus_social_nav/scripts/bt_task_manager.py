#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-4: Behavior Tree Task Planner & Human-Robot Interaction (HRI) Node (ROS Noetic)
Ticks the Campus Service Behavior Tree, dispatches navigation goals to move_base,
yields at narrow doorways, handles urgent task preemption, and publishes RViz HRI text.
"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from campus_social_nav_core.behavior_tree import (
    CAMPUS_LOCATIONS,
    CampusDeliveryBlackboard,
    build_campus_behavior_tree,
)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CampusTaskManagerNode:
    def __init__(self):
        rospy.init_node("bt_task_manager", anonymous=False)
        mode = rospy.get_param("~mode", "social")
        self.bb = CampusDeliveryBlackboard(
            initial_tasks=["student_affairs", "robotics_lab", "mail_room"],
            mode=mode,
        )
        self.tree = build_campus_behavior_tree()
        self._last_sent_goal = None

        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=5)
        self.humans_sub = rospy.Subscriber(
            "/campus_robot/tracked_humans", PoseArray, self.humans_cb, queue_size=10
        )
        self.intents_sub = rospy.Subscriber(
            "/campus_robot/human_intents", String, self.intents_cb, queue_size=10
        )
        self.new_task_sub = rospy.Subscriber(
            "/campus_robot/new_task", String, self.new_task_callback, queue_size=10
        )

        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=5)
        self.hri_pub = rospy.Publisher("/campus_robot/hri_state", String, queue_size=10)
        self.hri_marker_pub = rospy.Publisher(
            "/campus_robot/hri_marker", Marker, queue_size=5
        )
        rospy.loginfo("[CampusTaskManagerNode] Behavior Tree online.")

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.bb.robot_pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))

    def humans_cb(self, msg):
        humans = []
        for idx, p in enumerate(msg.poses):
            yaw = quat_to_yaw(p.orientation)
            spd = max(0.0, p.position.z)
            humans.append({
                "id": idx + 1,
                "x": p.position.x,
                "y": p.position.y,
                "speed": spd,
                "yaw": yaw,
            })
        self.bb.tracked_humans = humans

    def intents_cb(self, msg):
        try:
            raw = json.loads(msg.data)
            self.bb.intents = {int(k): v for k, v in raw.items()}
        except ValueError:
            pass

    def new_task_callback(self, msg):
        parts = msg.data.strip().split(":")
        priority = parts[0] if len(parts) == 2 else "normal_delivery"
        target = parts[-1]
        if target not in CAMPUS_LOCATIONS:
            rospy.logwarn("[CampusTaskManagerNode] Unknown target '%s'", target)
            return
        if priority == "urgent_delivery":
            self.bb.pending_urgent_task = target
        else:
            self.bb.task_queue.append(target)

    def _publish_goal(self, xy):
        if xy is None or xy == self._last_sent_goal:
            return
        self._last_sent_goal = xy
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.frame_id = "map"
        goal.pose.position.x = xy[0]
        goal.pose.position.y = xy[1]
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)

    def _publish_hri_feedback(self):
        self.hri_pub.publish(String(data=self.bb.hri_message))
        m = Marker()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.ns = "hri_text"
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = self.bb.robot_pose[0]
        m.pose.position.y = self.bb.robot_pose[1]
        m.pose.position.z = 1.15
        m.pose.orientation.w = 1.0
        m.scale.z = 0.28
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.95, 0.25, 1.0
        m.text = self.bb.hri_message
        self.hri_marker_pub.publish(m)

    def spin(self):
        rate = rospy.Rate(4.0)
        while not rospy.is_shutdown():
            self.tree.tick(self.bb)
            desired_xy = self.bb.yield_target_xy or self.bb.active_goal_xy
            self._publish_goal(desired_xy)
            self._publish_hri_feedback()
            rate.sleep()


if __name__ == "__main__":
    try:
        CampusTaskManagerNode().spin()
    except rospy.ROSInterruptException:
        pass
