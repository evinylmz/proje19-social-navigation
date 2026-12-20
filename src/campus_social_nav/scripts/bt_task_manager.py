#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-4: Behavior Tree Task Planner, MoveBaseAction Client & HRI LED Ring Manager
Uses `actionlib.SimpleActionClient('move_base', MoveBaseAction)` with automatic fallback
to `/move_base_simple/goal`, handles urgent task preemption (`cancel_goal`), narrow doorway
right-of-way yielding, and dynamic color-coded HRI LED ring visualization.
"""

import json
import math
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import PoseArray, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker

try:
    import actionlib
    from actionlib_msgs.msg import GoalStatus
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    HAS_ACTIONLIB = True
except ImportError:
    HAS_ACTIONLIB = False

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
        # Initial delivery queue can be set per scenario (e.g. by the IP-5 experiment runner):
        #   ~initial_tasks or /experiment/initial_tasks : list or "a,b,c" string
        default_tasks = ["student_affairs", "robotics_lab", "mail_room"]
        tasks = rospy.get_param(
            "~initial_tasks", rospy.get_param("/experiment/initial_tasks", default_tasks)
        )
        if isinstance(tasks, str):
            tasks = [t.strip() for t in tasks.split(",") if t.strip()]
        unknown = [t for t in tasks if t not in CAMPUS_LOCATIONS]
        if unknown:
            # Skip only the unknown entries; the rest of the requested queue still runs
            rospy.logwarn("[CampusTaskManagerNode] Unknown initial_tasks %s skipped.", unknown)
            tasks = [t for t in tasks if t in CAMPUS_LOCATIONS]
        if not tasks:
            rospy.logwarn("[CampusTaskManagerNode] No valid initial_tasks, using default.")
            tasks = default_tasks
        self.bb = CampusDeliveryBlackboard(initial_tasks=list(tasks), mode=mode)
        self.rate_hz = 4.0
        self.bb.tick_period_s = 1.0 / self.rate_hz
        self.bb.yield_timeout_s = float(
            rospy.get_param("~yield_timeout_s", self.bb.yield_timeout_s)
        )
        rospy.loginfo("[CampusTaskManagerNode] Initial task queue: %s", list(tasks))
        self.tree = build_campus_behavior_tree()
        # Subscriber callbacks run in their own threads; the tree, the blackboard and the
        # goal bookkeeping are only touched while holding this lock.
        self._lock = threading.Lock()
        self._last_sent_goal = None
        self._action_ready = False
        self._mb_client = None
        # move_base gives up on a goal it cannot plan to (ABORTED); send it again after a pause
        goal_retry_s = float(rospy.get_param("~goal_retry_s", 2.0))
        self._goal_retry_ticks = max(1, int(round(goal_retry_s * self.rate_hz)))
        self._failed_ticks = 0

        if HAS_ACTIONLIB:
            self._mb_client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
            self._action_ready = self._mb_client.wait_for_server(rospy.Duration(2.5))
            if self._action_ready:
                rospy.loginfo("[CampusTaskManagerNode] Connected to MoveBaseAction server.")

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
        rospy.loginfo("[CampusTaskManagerNode] Behavior Tree & HRI Ring online.")

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))
        with self._lock:
            self.bb.robot_pose = pose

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
        with self._lock:
            self.bb.tracked_humans = humans

    def intents_cb(self, msg):
        try:
            raw = json.loads(msg.data)
            intents = {int(k): v for k, v in raw.items() if isinstance(v, dict)}
        except (ValueError, TypeError, AttributeError):
            rospy.logwarn("[CampusTaskManagerNode] Ignoring malformed human_intents message.")
            return
        with self._lock:
            self.bb.intents = intents

    def new_task_callback(self, msg):
        parts = msg.data.strip().split(":")
        priority = parts[0] if len(parts) == 2 else "normal_delivery"
        target = parts[-1]
        if target not in CAMPUS_LOCATIONS:
            rospy.logwarn("[CampusTaskManagerNode] Unknown target '%s'", target)
            return
        with self._lock:
            if priority == "urgent_delivery":
                if self._action_ready and self._mb_client is not None:
                    self._mb_client.cancel_goal()
                self._last_sent_goal = None
                self.bb.pending_urgent_task = target
            else:
                self.bb.task_queue.append(target)

    def _dispatch_goal(self, xy):
        if not self._action_ready and self._mb_client is not None:
            self._action_ready = self._mb_client.wait_for_server(rospy.Duration(0.1))
            if self._action_ready:
                rospy.loginfo("[CampusTaskManagerNode] Connected to MoveBaseAction server.")
                self._last_sent_goal = None

        if xy is None:
            if self._last_sent_goal is not None and self._action_ready:
                self._mb_client.cancel_goal()
            self._last_sent_goal = None
            return

        if xy == self._last_sent_goal:
            if not self._goal_failed():
                self._failed_ticks = 0
                return
            self._failed_ticks += 1
            if self._failed_ticks < self._goal_retry_ticks:
                return
            rospy.logwarn(
                "[CampusTaskManagerNode] move_base gave up on goal (%.2f, %.2f), sending it again.",
                xy[0], xy[1],
            )
        self._failed_ticks = 0
        self._last_sent_goal = xy

        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position.x = xy[0]
        pose.pose.position.y = xy[1]
        pose.pose.orientation.w = 1.0

        if self._action_ready and self._mb_client is not None:
            mb_goal = MoveBaseGoal()
            mb_goal.target_pose = pose
            self._mb_client.send_goal(mb_goal)
        else:
            self.goal_pub.publish(pose)

    def _goal_failed(self):
        """True if move_base ended the current goal without reaching it."""
        if not self._action_ready or self._mb_client is None:
            return False
        return self._mb_client.get_state() in (GoalStatus.ABORTED, GoalStatus.REJECTED)

    def _publish_hri_feedback(self):
        now = rospy.Time.now()
        self.hri_pub.publish(String(data=self.bb.hri_message))

        # Determine HRI LED Ring color from state
        if self.bb.yield_target_xy is not None:
            r, g, b = 0.98, 0.65, 0.08  # Amber: Yielding at narrow doorway
        elif "ACIL" in self.bb.hri_message:
            r, g, b = 0.15, 0.72, 0.96  # Cyan: Urgent task preemption
        else:
            r, g, b = 0.13, 0.78, 0.38  # Emerald: Active social delivery

        text_m = Marker()
        text_m.header.stamp = now
        text_m.header.frame_id = "map"
        text_m.ns = "hri_text"
        text_m.id = 0
        text_m.type = Marker.TEXT_VIEW_FACING
        text_m.action = Marker.ADD
        text_m.pose.position.x = self.bb.robot_pose[0]
        text_m.pose.position.y = self.bb.robot_pose[1]
        text_m.pose.position.z = 1.18
        text_m.pose.orientation.w = 1.0
        text_m.scale.z = 0.26
        text_m.color.r, text_m.color.g, text_m.color.b, text_m.color.a = r, g, b, 1.0
        text_m.text = self.bb.hri_message
        self.hri_marker_pub.publish(text_m)

        ring_m = Marker()
        ring_m.header.stamp = now
        ring_m.header.frame_id = "map"
        ring_m.ns = "hri_led_ring"
        ring_m.id = 1
        ring_m.type = Marker.CYLINDER
        ring_m.action = Marker.ADD
        ring_m.pose.position.x = self.bb.robot_pose[0]
        ring_m.pose.position.y = self.bb.robot_pose[1]
        ring_m.pose.position.z = 0.70
        ring_m.pose.orientation.w = 1.0
        ring_m.scale.x, ring_m.scale.y, ring_m.scale.z = 0.42, 0.42, 0.06
        ring_m.color.r, ring_m.color.g, ring_m.color.b, ring_m.color.a = r, g, b, 0.90
        self.hri_marker_pub.publish(ring_m)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            with self._lock:
                self.tree.tick(self.bb)
                desired_xy = self.bb.yield_target_xy or self.bb.active_goal_xy
                self._dispatch_goal(desired_xy)
                self._publish_hri_feedback()
            rate.sleep()


if __name__ == "__main__":
    try:
        CampusTaskManagerNode().spin()
    except rospy.ROSInterruptException:
        pass
