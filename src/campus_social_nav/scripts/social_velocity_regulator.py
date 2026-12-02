#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-3: Proxemics Social Costmap, PointCloud2 move_base Obstacle Bridge & Velocity Regulator
1) Publishes `/campus_robot/social_costmap` (OccupancyGrid for RViz)
2) Publishes `/campus_robot/social_cost_cloud` (PointCloud2 consumed directly by move_base
   global_costmap & local_costmap so TEB/GlobalPlanner natively detours around Asymmetric
   Gaussian personal spaces and F-formation group o-spaces in 3D Gazebo!)
3) Scales `/cmd_vel` smoothly inside personal space or rear approaches.
"""

import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

import rospy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import PointCloud2, PointField

from campus_social_nav_core.proxemics import (
    compute_social_velocity_scale,
    total_social_cost,
)
from campus_social_nav_core.tracking import detect_f_formations


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pack_xyz_pointcloud2(points_xyz, frame_id, stamp):
    """Creates a sensor_msgs/PointCloud2 message from a list of (x, y, z) tuples."""
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points_xyz)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points_xyz)
    msg.is_dense = True
    buf = bytearray()
    for x, y, z in points_xyz:
        buf.extend(struct.pack("<fff", float(x), float(y), float(z)))
    msg.data = bytes(buf)
    return msg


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
        self.cloud_pub = rospy.Publisher(
            "/campus_robot/social_cost_cloud", PointCloud2, queue_size=2
        )
        self.timer = rospy.Timer(rospy.Duration(0.20), self.publish_social_layers)
        rospy.loginfo("[SocialVelocityRegulator] Active in '%s' mode (PointCloud2 bridge ON).", self.mode)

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

    def publish_social_layers(self, _event):
        now = rospy.Time.now()
        res = 0.20
        cells = 40
        rx, ry, _ = self.robot_pose
        origin_x = rx - 0.5 * cells * res
        origin_y = ry - 0.5 * cells * res
        groups = detect_f_formations(self.tracked_humans)

        grid = OccupancyGrid()
        grid.header.stamp = now
        grid.header.frame_id = "map"
        grid.info.resolution = res
        grid.info.width = cells
        grid.info.height = cells
        grid.info.origin.position.x = origin_x
        grid.info.origin.position.y = origin_y
        grid.info.origin.orientation.w = 1.0

        data = []
        cloud_pts = []
        for r in range(cells):
            py = origin_y + (r + 0.5) * res
            for c in range(cells):
                px = origin_x + (c + 0.5) * res
                sc = total_social_cost(px, py, self.tracked_humans, groups, mode=self.mode)
                data.append(min(100, int(round(85.0 * sc))))
                # Inject high-discomfort social contours (intimate + group o-space core) into move_base costmap
                # while keeping the robot's own footprint + inflation margin clear so it never self-traps
                if sc >= 0.72 and math.hypot(px - rx, py - ry) > 0.58:
                    cloud_pts.append((px, py, 0.25))

        # Add 360-deg raytrace-clearing ring between obstacle_range (4.5m) and raytrace_range (5.0m)
        # so moving pedestrians do not leave stale dynamic obstacle trails in costmap_2d
        for k in range(72):
            ang = 2.0 * math.pi * (k / 72.0)
            cloud_pts.append((rx + 4.75 * math.cos(ang), ry + 4.75 * math.sin(ang), 0.25))

        grid.data = data
        self.costmap_pub.publish(grid)
        self.cloud_pub.publish(pack_xyz_pointcloud2(cloud_pts, "map", now))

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
