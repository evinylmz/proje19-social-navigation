#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-2: Human Motion Prediction (SFM) & Bayesian Intent Inference Node (ROS Noetic)
Publishes predicted 3.0s trajectories and inferred behavioral intent labels to RViz & Task Planner.
"""

import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import Point, PoseArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from campus_social_nav_core.prediction import BayesianIntentInferencer, predict_sfm_trajectories
from campus_social_nav_core.tracking import StableIdAssigner, detect_f_formations


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class IntentPredictorNode:
    def __init__(self):
        rospy.init_node("intent_predictor_node", anonymous=False)
        self.horizon_sec = rospy.get_param("~prediction_horizon_sec", 3.0)
        self.dt = rospy.get_param("~dt", 0.2)
        self.inferencer = BayesianIntentInferencer()
        self.id_assigner = StableIdAssigner()
        self.robot_pose = (0.0, 0.0, 0.0)

        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=5)
        self.sub_humans = rospy.Subscriber(
            "/campus_robot/tracked_humans", PoseArray, self.humans_cb, queue_size=10
        )
        self.pred_markers_pub = rospy.Publisher(
            "/campus_robot/predicted_trajectories", MarkerArray, queue_size=10
        )
        self.intent_json_pub = rospy.Publisher(
            "/campus_robot/human_intents", String, queue_size=10
        )
        rospy.loginfo("[IntentPredictorNode] Ready (horizon=%.1fs).", self.horizon_sec)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.robot_pose = (p.x, p.y, yaw)

    def humans_cb(self, msg):
        tracked = []
        for p in msg.poses:
            yaw = quat_to_yaw(p.orientation)
            spd = max(0.0, p.position.z)
            tracked.append({
                "x": p.position.x,
                "y": p.position.y,
                "vx": spd * math.cos(yaw),
                "vy": spd * math.sin(yaw),
                "speed": spd,
                "yaw": yaw,
            })

        # Beliefs must follow the person, not the list position
        for h, stable_id in zip(tracked, self.id_assigner.assign(tracked)):
            h["id"] = stable_id

        groups = detect_f_formations(tracked)
        intents = self.inferencer.infer(tracked, groups, self.robot_pose)
        trajs = predict_sfm_trajectories(
            tracked, intents, self.robot_pose, horizon_sec=self.horizon_sec, dt=self.dt
        )

        # Interface contract with bt_task_manager: keys are 1-based positions in tracked_humans
        by_position = {str(i + 1): intents[h["id"]] for i, h in enumerate(tracked)}
        self.intent_json_pub.publish(String(data=json.dumps(by_position)))

        ma = MarkerArray()
        for h in tracked:
            hid = h["id"]
            line = Marker()
            line.header = msg.header
            line.ns = "sfm_trajectories"
            line.id = hid
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.06
            line.pose.orientation.w = 1.0
            line.color.r, line.color.g, line.color.b, line.color.a = 0.15, 0.75, 0.95, 0.85
            line.lifetime = rospy.Duration(0.3)
            for fx, fy, _, _ in trajs.get(hid, []):
                line.points.append(Point(x=fx, y=fy, z=0.08))
            ma.markers.append(line)
        self.pred_markers_pub.publish(ma)


if __name__ == "__main__":
    try:
        IntentPredictorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
