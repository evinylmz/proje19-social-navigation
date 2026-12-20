#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-1: Built-in ROS Noetic Campus Crowd & Gazebo Actor Simulator Node
Simulates dynamic campus pedestrians (walking crowds, sudden stops, chatting F-formation
groups, and narrow doorway crossers), updates 3D human cylinders in Gazebo (optional),
publishes RViz human body/heading markers, and feeds `/campus_robot/raw_human_detections`.
"""

import math
import random
import rospy
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose, PoseArray, Quaternion
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quat(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


class CampusCrowdSimNode:
    def __init__(self):
        rospy.init_node("campus_crowd_sim_node", anonymous=False)
        self.scenario = rospy.get_param("~scenario", "S1_corridor_crowd")
        self.rate_hz = rospy.get_param("~rate", 20.0)
        self.sync_gazebo = rospy.get_param("~sync_gazebo", False)
        # Repeatable randomness for Monte Carlo runs (IP-5 experiments).
        # seed < 0 or speed_jitter == 0 -> original deterministic scenario.
        self.seed = int(rospy.get_param("~seed", rospy.get_param("/experiment/seed", -1)))
        self.speed_jitter = float(
            rospy.get_param("~speed_jitter", rospy.get_param("/experiment/speed_jitter", 0.0))
        )

        self.robot_xy = (0.0, 0.0)
        self.start_time = rospy.Time.now().to_sec()
        self.agents = self._init_scenario_agents(self.scenario)
        self._apply_random_perturbation()

        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=5)
        self.det_pub = rospy.Publisher(
            "/campus_robot/raw_human_detections", PoseArray, queue_size=10
        )
        self.vis_pub = rospy.Publisher(
            "/campus_robot/crowd_markers", MarkerArray, queue_size=10
        )
        self.gz_pub = (
            rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=20)
            if self.sync_gazebo
            else None
        )
        rospy.loginfo(
            "[CampusCrowdSimNode] Scenario '%s' active with %d pedestrians.",
            self.scenario,
            len(self.agents),
        )

    def _init_scenario_agents(self, scen):
        if scen == "S2_student_groups":
            return [
                {"id": 1, "x": 7.2, "y": 0.35, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "waypoints": [], "spd": 0.0},
                {"id": 2, "x": 7.2, "y": -0.95, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "waypoints": [], "spd": 0.0},
                {"id": 3, "x": 13.8, "y": 0.95, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "waypoints": [], "spd": 0.0},
                {"id": 4, "x": 13.8, "y": -0.35, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "waypoints": [], "spd": 0.0},
            ]
        if scen == "S3_narrow_doorway":
            return [
                {"id": 1, "x": 9.02, "y": -4.2, "vx": 0.0, "vy": 0.6, "yaw": 1.57, "waypoints": [(9.02, 0.9), (2.0, 0.9)], "spd": 0.62},
                {"id": 2, "x": 14.0, "y": 0.5, "vx": -0.55, "vy": 0.0, "yaw": 3.14, "waypoints": [(2.0, 0.5), (16.0, 0.5)], "spd": 0.55},
            ]
        # Default S1 / S4 mixed campus flow + group
        return [
            {"id": 1, "x": 7.5, "y": 0.15, "vx": -0.60, "vy": 0.0, "yaw": 3.14, "waypoints": [(-0.5, 0.15), (18.5, 0.15)], "spd": 0.60},
            {"id": 2, "x": 13.0, "y": -0.30, "vx": -0.62, "vy": 0.0, "yaw": 3.14, "waypoints": [(-0.5, -0.30), (18.5, -0.30)], "spd": 0.62},
            {"id": 3, "x": 13.5, "y": 1.20, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "waypoints": [], "spd": 0.0},
            {"id": 4, "x": 13.5, "y": 0.10, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "waypoints": [], "spd": 0.0},
        ]

    def _apply_random_perturbation(self):
        """Perturb pedestrian speeds (+-speed_jitter) and start positions for one seed."""
        if self.seed < 0 or self.speed_jitter <= 0.0:
            return
        rng = random.Random(self.seed)
        j = self.speed_jitter
        for ag in self.agents:
            if ag["spd"] > 0.01:
                # Walking pedestrian: speed +-j, start point shifted along its walking direction (+-j * 3 m)
                scale = 1.0 + rng.uniform(-j, j)
                ag["spd"] *= scale
                ag["vx"] *= scale
                ag["vy"] *= scale
                # shift along the walking direction so pedestrians stay in their lane / doorway
                hx, hy = ag["vx"], ag["vy"]
                hn = math.hypot(hx, hy) or 1.0
                shift = rng.uniform(-j, j) * 3.0
                ag["x"] += shift * hx / hn
                ag["y"] += shift * hy / hn
            else:
                # Standing (group) member: small position change, group stays intact
                ag["x"] += rng.uniform(-j, j)
                ag["y"] += rng.uniform(-j, j) * 0.5
        rospy.loginfo(
            "[CampusCrowdSimNode] Random perturbation applied (seed=%d, jitter=+-%.0f%%).",
            self.seed, j * 100.0,
        )

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.robot_xy = (p.x, p.y)

    def _step_agents(self, dt):
        rx, ry = self.robot_xy
        for ag in self.agents:
            if not ag["waypoints"] or ag["spd"] <= 0.01:
                continue
            gx, gy = ag["waypoints"][0]
            dx, dy = gx - ag["x"], gy - ag["y"]
            dist = math.hypot(dx, dy)
            if dist < 0.35:
                # Cycle patrol waypoints continuously
                ag["waypoints"].append(ag["waypoints"].pop(0))
                continue

            v_des_x = ag["spd"] * (dx / dist)
            v_des_y = ag["spd"] * (dy / dist)
            fx = (v_des_x - ag["vx"]) / 0.5
            fy = (v_des_y - ag["vy"]) / 0.5

            dr = math.hypot(ag["x"] - rx, ag["y"] - ry)
            if 0.05 < dr < 1.15:
                rep = 1.3 * math.exp((0.50 - dr) / 0.28)
                fx += rep * ((ag["x"] - rx) / dr)
                fy += rep * ((ag["y"] - ry) / dr)

            ag["vx"] += fx * dt
            ag["vy"] += fy * dt
            ag["x"] += ag["vx"] * dt
            ag["y"] += ag["vy"] * dt
            if math.hypot(ag["vx"], ag["vy"]) > 0.06:
                ag["yaw"] = math.atan2(ag["vy"], ag["vx"])

    def spin(self):
        dt = 1.0 / self.rate_hz
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            self._step_agents(dt)
            now = rospy.Time.now()

            pa = PoseArray()
            pa.header.stamp = now
            pa.header.frame_id = "map"
            ma = MarkerArray()

            for ag in self.agents:
                p = Pose()
                p.position.x = ag["x"]
                p.position.y = ag["y"]
                p.position.z = float(ag["id"])
                p.orientation = yaw_to_quat(ag["yaw"])
                pa.poses.append(p)

                m = Marker()
                m.header = pa.header
                m.ns = "campus_humans"
                m.id = ag["id"]
                m.type = Marker.ARROW
                m.action = Marker.ADD
                m.pose.position.x = ag["x"]
                m.pose.position.y = ag["y"]
                m.pose.position.z = 0.85
                m.pose.orientation = yaw_to_quat(ag["yaw"])
                m.scale.x, m.scale.y, m.scale.z = 0.65, 0.22, 0.22
                m.color.r, m.color.g, m.color.b, m.color.a = 0.12, 0.48, 0.92, 0.95
                ma.markers.append(m)

                if self.gz_pub is not None:
                    ms = ModelState()
                    ms.model_name = f"campus_human_{ag['id']}"
                    ms.pose.position.x = ag["x"]
                    ms.pose.position.y = ag["y"]
                    ms.pose.position.z = 0.0
                    ms.pose.orientation = yaw_to_quat(ag["yaw"])
                    ms.reference_frame = "world"
                    self.gz_pub.publish(ms)

            self.det_pub.publish(pa)
            self.vis_pub.publish(ma)
            rate.sleep()


if __name__ == "__main__":
    try:
        CampusCrowdSimNode().spin()
    except rospy.ROSInterruptException:
        pass

