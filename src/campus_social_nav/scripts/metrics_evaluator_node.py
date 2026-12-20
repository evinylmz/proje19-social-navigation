#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-5: Quantitative Comfort, Safety & Efficiency Trade-off Evaluator (ROS Noetic)
Records continuous metrics via EpisodeMetricsTracker and appends one CSV row per episode.

Episode boundaries (for repeatable 3D Gazebo experiments):
  * Start : the first time the robot actually moves (|v| > ~start_speed_threshold).
            Gazebo / move_base start-up time is therefore NOT counted in time_to_goal_s.
  * End   : the Behavior Tree reports completion of the episode goal on
            /campus_robot/hri_state ("TESLIMAT TAMAMLANDI ... <goal_task>").
            The row is written immediately, so metrics after arrival are not counted.
  * If the episode never completes (timeout / Ctrl+C), the row is written on shutdown
    with goal_reached = False. If the robot never moved at all, no row is written.

Experiment parameters (optional, set by simulation/run_gazebo_experiments.py):
  /experiment/goal_task    BT location name that ends the episode (e.g. "east_hall").
                           If empty, any "TAMAMLANDI" message ends the episode.
  /experiment/run_id       Repetition index (logged to CSV).
  /experiment/seed         Random seed of the crowd for this run (logged to CSV).
  /experiment/output_file  CSV file name inside output_dir (default: ros_live_runs.csv).
"""

import csv
import math
import os
import sys
import threading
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


def is_goal_completion(message, goal_task):
    """True if an HRI message reports completion of `goal_task` (or of any task if empty)."""
    if "TAMAMLANDI" not in message or message.startswith("TUM TESLIMATLAR"):
        return False
    if not goal_task:
        return True
    # BT formats: "TESLIMAT TAMAMLANDI (<task>) -> ..." and "TESLIMAT TAMAMLANDI: <task>"
    head = message.split("->")[0].strip()  # ignore "-> Siradaki hedef: <next>"
    return f"({goal_task})" in head or head == f"TESLIMAT TAMAMLANDI: {goal_task}"


class MetricsEvaluatorNode:
    def __init__(self):
        rospy.init_node("metrics_evaluator_node", anonymous=False)
        self.mode = rospy.get_param("~mode", "social")
        self.scenario = rospy.get_param("~scenario", "S1_corridor_crowd")
        self.output_dir = rospy.get_param("~output_dir", "results")
        self.output_file = rospy.get_param(
            "/experiment/output_file", rospy.get_param("~output_file", "ros_live_runs.csv")
        )
        self.goal_task = str(rospy.get_param("/experiment/goal_task", "")).strip()
        self.run_id = rospy.get_param("/experiment/run_id", -1)
        self.seed = rospy.get_param("/experiment/seed", -1)
        self.start_speed = rospy.get_param("~start_speed_threshold", 0.03)
        optimal_len = rospy.get_param("~optimal_path_len", 19.5)

        self.robot_pose = (0.0, 0.0, 0.0)
        self.robot_vel = (0.0, 0.0)
        self.tracked_humans = []
        self.goal_reached = False
        self.started = False
        self.finished = False
        self.saved = False
        self._lock = threading.Lock()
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
        rospy.loginfo(
            "[MetricsEvaluatorNode] %s / %s  run=%s seed=%s goal_task='%s' -> %s",
            self.scenario, self.mode, self.run_id, self.seed,
            self.goal_task or "(any)", self.output_file,
        )

    def hri_cb(self, msg):
        if self.finished or not is_goal_completion(msg.data, self.goal_task):
            return
        with self._lock:
            self.goal_reached = True
            self.finished = True
        rospy.loginfo("[MetricsEvaluatorNode] Episode goal reached: %s", msg.data)
        self.save_summary_csv()

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        v = msg.twist.twist.linear.x
        self.robot_pose = (p.x, p.y, yaw)
        self.robot_vel = (v * math.cos(yaw), v * math.sin(yaw))
        if not self.started and abs(v) > self.start_speed:
            self.started = True
            # Path length is measured from where the robot actually starts moving.
            self.tracker._prev_xy = (p.x, p.y)
            rospy.loginfo("[MetricsEvaluatorNode] Robot started moving, episode timer running.")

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
        if not self.started or self.finished:
            return
        groups = detect_f_formations(self.tracked_humans)
        rx, ry, _ = self.robot_pose
        sc = total_social_cost(rx, ry, self.tracked_humans, groups, mode=self.mode)
        with self._lock:
            if not self.finished:
                self.tracker.update(
                    0.1, self.robot_pose, self.robot_vel, self.tracked_humans, groups, sc
                )

    def save_summary_csv(self):
        with self._lock:
            if self.saved:
                return
            self.saved = True
            if not self.started:
                # Robot never moved (e.g. start-up failure): no episode to record.
                rospy.logwarn("[MetricsEvaluatorNode] Robot never started moving; no row written.")
                return
            self.finished = True
            row = self.tracker.summary(goal_reached=self.goal_reached)

        row["run_id"] = self.run_id
        row["seed"] = self.seed
        os.makedirs(self.output_dir, exist_ok=True)
        csv_path = os.path.join(self.output_dir, self.output_file)
        file_exists = os.path.isfile(csv_path)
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
