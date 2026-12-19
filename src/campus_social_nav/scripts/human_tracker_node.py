#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-2: Human Detection & Multi-Person Kalman Tracking Node (ROS Noetic)
Subscribes to PoseArray detections (or PedSim/LiDAR clusters), runs Kalman smoothing,
and publishes tracked human poses + F-formation conversation group markers.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from visualization_msgs.msg import Marker, MarkerArray

from campus_social_nav_core.tracking import MultiHumanTracker, detect_f_formations


def yaw_to_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HumanTrackerNode:
    def __init__(self):
        rospy.init_node("human_tracker_node", anonymous=False)
        self.publish_rate = rospy.get_param("~publish_rate", 10.0)
        self.group_dist = rospy.get_param("~group_distance_threshold", 1.8)
        self.tracker = MultiHumanTracker(gating_dist=1.2)
        self.latest_detections = None  # None = no new detection message since the last step

        self.det_sub = rospy.Subscriber(
            "/campus_robot/raw_human_detections", PoseArray, self.det_cb, queue_size=10
        )
        self.tracked_pub = rospy.Publisher(
            "/campus_robot/tracked_humans", PoseArray, queue_size=10
        )
        self.group_markers_pub = rospy.Publisher(
            "/campus_robot/group_formations", MarkerArray, queue_size=10
        )
        rospy.loginfo("[HumanTrackerNode] Running at %.1f Hz.", self.publish_rate)

    def det_cb(self, msg):
        dets = []
        for p in msg.poses:
            det = {
                "x": p.position.x,
                "y": p.position.y,
            }
            if p.position.z >= 0.5:
                det["id"] = int(round(p.position.z))
                det["yaw"] = quat_to_yaw(p.orientation)
            dets.append(det)
        self.latest_detections = dets

    def spin(self):
        dt = 1.0 / self.publish_rate
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            # Use each detection message once. Re-feeding an old one would hold people in
            # place forever when the detector stops and bias the velocity estimate low.
            detections, self.latest_detections = self.latest_detections, None
            tracked = self.tracker.step(detections or [], dt)
            groups = detect_f_formations(tracked, max_member_dist=self.group_dist)

            pa = PoseArray()
            pa.header.stamp = rospy.Time.now()
            pa.header.frame_id = "map"
            for h in tracked:
                pose = Pose()
                pose.position.x = h["x"]
                pose.position.y = h["y"]
                pose.position.z = h["speed"]  # Encode speed in z for lightweight transport
                pose.orientation = yaw_to_quat(h["yaw"])
                pa.poses.append(pose)
            self.tracked_pub.publish(pa)

            ma = MarkerArray()
            for idx, g in enumerate(groups):
                m = Marker()
                m.header = pa.header
                m.ns = "f_formations"
                m.id = idx
                m.type = Marker.CYLINDER
                m.action = Marker.ADD
                m.pose.position.x = g["cx"]
                m.pose.position.y = g["cy"]
                m.pose.position.z = 0.05
                m.pose.orientation.w = 1.0
                m.scale.x = 2.0 * g["radius"]
                m.scale.y = 2.0 * g["radius"]
                m.scale.z = 0.10
                m.color.r, m.color.g, m.color.b, m.color.a = 0.95, 0.35, 0.20, 0.45
                m.lifetime = rospy.Duration(0.3)
                ma.markers.append(m)
            self.group_markers_pub.publish(ma)
            rate.sleep()


if __name__ == "__main__":
    try:
        HumanTrackerNode().spin()
    except rospy.ROSInterruptException:
        pass
