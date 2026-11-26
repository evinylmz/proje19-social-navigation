#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-3: Proxemics Social Costmap Publisher & Social Velocity Regulator (ROS Noetic)
Publishes local OccupancyGrid social cost layer (Asymmetric Gaussian + F-Formation)
and regulates /cmd_vel near humans.
"""

import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import OccupancyGrid, Odometry

from campus_social_nav_core.proxemics import (
    compute_social_velocity_scale,
    total_social_cost,
)
from campus_social_nav_core.tracking import detect_f_formations


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SocialVelocityAndCostmapNode:
    def __init__(self):
        rospy.init_node("social_velocity_regulator", anonymous=False)
        self.mode = rospy.get_param("~mode", "social")
        self.personal_radius = rospy.get_param("~personal_radius", 1.25)
        self.intimate_radius = rospy.get_param("~intimate_radius", 0.45)

        self.robot_pose = (0.0, 0.0, 0.0)
        self.tracked_humans = []

        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=5)
        self.humans_sub = rospy.Subscriber(
            "/campus_robot/tracked_humans", PoseArray, self.humans_cb, queue_size=10
        )
        self.cmd_sub = rospy.Subscriber(
            "/move_base/cmd_vel", Twist, self.cmd_callback, queue_size=10
        )
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.costmap_pub = rospy.Publisher(
            "/campus_robot/social_costmap", OccupancyGrid, queue_size=2
        )
        self.timer = rospy.Timer(rospy.Duration(0.25), self.publish_local_social_grid)
        rospy.loginfo("[SocialVelocityRegulator] Active in '%s' mode.", self.mode)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.robot_pose = (p.x, p.y, quat_to_yaw(msg.pose.pose.orientation))

    def humans_cb(self, msg):
        humans = []
        for idx, p in enumerate(msg.poses):
            yaw = quat_to_yaw(p.orientation)
            spd = max(0.0, p.position.z)
            humans.append({
                "id": idx + 1,
                "x": p.position.x,
                "y": p.position.y,
                "vx": spd * math.cos(yaw),
                "vy": spd * math.sin(yaw),
                "speed": spd,
                "yaw": yaw,
            })
        self.tracked_humans = humans

    def publish_local_social_grid(self, _event):
        # 8m x 8m rolling window around robot at 0.20m resolution
        res = 0.20
        cells = 40
        rx, ry, _ = self.robot_pose
        origin_x = rx - 0.5 * cells * res
        origin_y = ry - 0.5 * cells * res
        groups = detect_f_formations(self.tracked_humans)

        grid = OccupancyGrid()
        grid.header.stamp = rospy.Time.now()
        grid.header.frame_id = "map"
        grid.info.resolution = res
        grid.info.width = cells
        grid.info.height = cells
        grid.info.origin.position.x = origin_x
        grid.info.origin.position.y = origin_y
        grid.info.origin.orientation.w = 1.0

        data = []
        for r in range(cells):
            py = origin_y + (r + 0.5) * res
            for c in range(cells):
                px = origin_x + (c + 0.5) * res
                sc = total_social_cost(px, py, self.tracked_humans, groups, mode=self.mode)
                data.append(min(100, int(round(85.0 * sc))))
        grid.data = data
        self.costmap_pub.publish(grid)

    def cmd_callback(self, twist_msg):
        if self.mode == "geometric_baseline":
            self.cmd_pub.publish(twist_msg)
            return

        scale = compute_social_velocity_scale(
            self.robot_pose,
            self.tracked_humans,
            intimate_radius=self.intimate_radius,
            personal_radius=self.personal_radius,
        )
        scaled = Twist()
        scaled.linear.x = twist_msg.linear.x * scale
        scaled.angular = twist_msg.angular
        self.cmd_pub.publish(scaled)


if __name__ == "__main__":
    try:
        SocialVelocityAndCostmapNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
