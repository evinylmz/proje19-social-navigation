# -*- coding: utf-8 -*-
"""
IP-5: Quantitative Comfort, Safety, and Task Efficiency Trade-off Metrics.
"""

import math


class EpisodeMetricsTracker:
    def __init__(self, scenario_name, mode_name, start_xy, optimal_path_len):
        self.scenario = scenario_name
        self.mode = mode_name
        self.optimal_path_len = max(0.1, float(optimal_path_len))

        self.elapsed_s = 0.0
        self.path_length_m = 0.0
        self.min_surface_dist_m = float("inf")
        self.intimate_violation_s = 0.0
        self.personal_violation_s = 0.0
        self.group_intrusions = 0
        self.collisions = 0
        self.social_cost_integral = 0.0

        self._prev_xy = start_xy
        self._prev_vel = (0.0, 0.0)
        self._prev_acc = (0.0, 0.0)
        self._jerk_sq_sum = 0.0
        self._steps = 0
        self._inside_groups = set()
        self._in_collision = False

    def update(self, dt, robot_pose, robot_vel, tracked_humans, groups, instant_social_cost=0.0):
        rx, ry, _ = robot_pose
        vx, vy = robot_vel
        self.elapsed_s += dt
        self._steps += 1

        step_dist = math.hypot(rx - self._prev_xy[0], ry - self._prev_xy[1])
        self.path_length_m += step_dist
        self._prev_xy = (rx, ry)

        # Linear jerk calculation for motion smoothness
        ax = (vx - self._prev_vel[0]) / dt
        ay = (vy - self._prev_vel[1]) / dt
        jx = (ax - self._prev_acc[0]) / dt
        jy = (ay - self._prev_acc[1]) / dt
        if self._steps > 2:
            self._jerk_sq_sum += (jx * jx + jy * jy) * dt
        self._prev_vel = (vx, vy)
        self._prev_acc = (ax, ay)

        # Human proximity & Hall (1966) zone violations (surface-to-surface distance)
        nearest_surf = float("inf")
        nearest_center = float("inf")
        for h in tracked_humans:
            cd = math.hypot(rx - h["x"], ry - h["y"])
            sd = max(0.0, cd - 0.47)  # r_human (0.25m) + r_robot (0.22m)
            nearest_center = min(nearest_center, cd)
            nearest_surf = min(nearest_surf, sd)

        self.min_surface_dist_m = min(self.min_surface_dist_m, nearest_surf)

        if nearest_center < 0.47:
            if not self._in_collision:
                self.collisions += 1
                self._in_collision = True
        else:
            self._in_collision = False

        if nearest_surf < 0.45:
            self.intimate_violation_s += dt
        elif nearest_surf < 1.20:
            self.personal_violation_s += dt

        # F-formation group o-space intrusion transitions
        current_groups = set()
        for idx, g in enumerate(groups):
            gid = tuple(sorted(g["members"])) if g.get("members") else idx
            if math.hypot(rx - g["cx"], ry - g["cy"]) < g["radius"]:
                current_groups.add(gid)
                if gid not in self._inside_groups:
                    self.group_intrusions += 1
        self._inside_groups = current_groups

        self.social_cost_integral += instant_social_cost * dt

    def summary(self, goal_reached=True):
        eff = min(1.0, self.optimal_path_len / max(self.optimal_path_len, self.path_length_m))
        rms_jerk = math.sqrt(self._jerk_sq_sum / max(0.1, self.elapsed_s))
        return {
            "scenario": self.scenario,
            "mode": self.mode,
            "goal_reached": bool(goal_reached),
            "time_to_goal_s": round(self.elapsed_s, 2),
            "path_length_m": round(self.path_length_m, 2),
            "path_efficiency": round(eff, 3),
            "min_human_dist_m": round(self.min_surface_dist_m, 3)
            if self.min_surface_dist_m < float("inf")
            else -1.0,
            "intimate_violation_s": round(self.intimate_violation_s, 2),
            "personal_violation_s": round(self.personal_violation_s, 2),
            "group_intrusions": int(self.group_intrusions),
            "collisions": int(self.collisions),
            "rms_jerk": round(rms_jerk, 3),
            "social_cost_integral": round(self.social_cost_integral, 2),
        }

