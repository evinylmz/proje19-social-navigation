#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-5: Quantitative Comfort, Safety & Efficiency Trade-off Evaluator (ROS Noetic)
Records continuous metrics via EpisodeMetricsTracker and appends CSV results on shutdown.
"""

import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from campus_social_nav_core.metrics import EpisodeMetricsTracker
from campus_social_nav_core.proxemics import total_social_cost
from campus_social_nav_core.tracking import detect_f_formations


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MetricsEvaluatorNode:
    def __init__(self):
        rospy.init_node("metrics_evaluator_node", anonymous=False)
        self.mode = rospy.get_param("~mode", "social")
        self.scenario = rospy.get_param("~scenario", "S1_corridor_crowd")
        self.output_dir = rospy.get_param("~output_dir", "results")
        self.output_file = rospy.get_param("~output_file", "ros_live_runs.csv")
        optimal_len = rospy.get_param("~optimal_path_len", 19.5)

        self.robot_pose = (0.0, 0.0, 0.0)
        self.robot_vel = (0.0, 0.0)
        self.tracked_humans = []
        self.goal_reached = False
        self.tracker = EpisodeMetricsTracker(
            self.scenario, self.mode, start_xy=(0.0, 0.0), optimal_path_len=optimal_len
        )

        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=10)
        self.humans_sub = rospy.Subscriber(
            "/campus_robot/tracked_humans", PoseArray, self.humans_cb, queue_size=10
        )
        self.hri_sub = rospy.Subscriber(
            "/campus_robot/hri_state", String, self.hri_cb, queue_size=10
        )
        self.timer = rospy.Timer(rospy.Duration(0.1), self.step_metrics)
        rospy.on_shutdown(self.save_summary_csv)

    def hri_cb(self, msg):
        if "TAMAMLANDI" in msg.data:
            self.goal_reached = True

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        v = msg.twist.twist.linear.x
        self.robot_pose = (p.x, p.y, yaw)
        self.robot_vel = (v * math.cos(yaw), v * math.sin(yaw))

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
        self.tracked_humans = humans

    def step_metrics(self, _event):
        groups = detect_f_formations(self.tracked_humans)
        rx, ry, _ = self.robot_pose
        sc = total_social_cost(rx, ry, self.tracked_humans, groups, mode=self.mode)
        self.tracker.update(
            0.1, self.robot_pose, self.robot_vel, self.tracked_humans, groups, sc
        )

    def save_summary_csv(self):
        os.makedirs(self.output_dir, exist_ok=True)
        csv_path = os.path.join(self.output_dir, self.output_file)
        file_exists = os.path.isfile(csv_path)
        row = self.tracker.summary(goal_reached=self.goal_reached)
        fieldnames = ["timestamp"] + list(row.keys())

        with open(csv_path, mode="a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            if not file_exists:
                writer.writeheader()
            row["timestamp"] = time.strftime("%Y-%m-%d %H:%M:%S")
            writer.writerow(row)
        rospy.loginfo("[MetricsEvaluatorNode] Saved summary to %s", csv_path)


if __name__ == "__main__":
    try:
        MetricsEvaluatorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
