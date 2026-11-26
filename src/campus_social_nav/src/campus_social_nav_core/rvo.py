# -*- coding: utf-8 -*-
"""
Alternative Navigation Strategy: Reciprocal Velocity Obstacles (RVO / ORCA-inspired)
(van den Berg et al., 2008 / 2011).

Evaluates candidate velocities in velocity space assuming reciprocal collision avoidance
between dynamic agents, without explicit Proxemics group formations or doorway yielding.
"""

import math


def compute_rvo_velocity(
    robot_pose,
    robot_vel,
    goal_xy,
    tracked_humans,
    wall_dist_fn,
    v_pref_max=0.88,
    combined_radius=0.58,
    time_horizon=2.6,
    reciprocity_alpha=0.50,
):
    """
    Selects velocity v_cand minimizing ||v_cand - v_pref|| + RVO time-to-collision penalty.
    reciprocity_alpha = 0.50 models standard RVO assumption that humans take 50% avoidance share.
    """
    rx, ry, ryaw = robot_pose
    cur_vx, cur_vy = robot_vel
    gx, gy = goal_xy

    dx_g, dy_g = gx - rx, gy - ry
    dist_g = math.hypot(dx_g, dy_g)
    if dist_g < 1e-4:
        return 0.0, 0.0, ryaw

    pref_speed = min(v_pref_max, max(0.25, dist_g))
    v_pref_x = pref_speed * (dx_g / dist_g)
    v_pref_y = pref_speed * (dy_g / dist_g)

    best_cost = float("inf")
    best_vx, best_vy = 0.0, 0.0

    # Sample polar velocity disk
    angles = [i * (2.0 * math.pi / 28.0) for i in range(28)]
    speeds = [0.20, 0.45, 0.68, v_pref_max]

    for ang in angles:
        for spd in speeds:
            vx = spd * math.cos(ang)
            vy = spd * math.sin(ang)

            # Check static wall clearance over short lookahead
            wall_ok = True
            for step_t in (0.35, 0.70, 1.05):
                if wall_dist_fn(rx + vx * step_t, ry + vy * step_t) < 0.26:
                    wall_ok = False
                    break
            if not wall_ok:
                continue

            # RVO apex shifted by reciprocity_alpha * v_human + (1 - alpha) * cur_v_robot
            min_ttc = float("inf")
            collision_imminent = False
            for h in tracked_humans:
                px = h["x"] - rx
                py = h["y"] - ry
                # Effective relative velocity under RVO reciprocity assumption
                apex_vx = (1.0 - reciprocity_alpha) * cur_vx + reciprocity_alpha * h["vx"]
                apex_vy = (1.0 - reciprocity_alpha) * cur_vy + reciprocity_alpha * h["vy"]
                rvx = vx - apex_vx
                rvy = vy - apex_vy

                # Solve earliest intersection time t > 0 with disc of radius `combined_radius`
                a = rvx * rvx + rvy * rvy
                if a < 1e-6:
                    continue
                b = -2.0 * (px * rvx + py * rvy)
                c = (px * px + py * py) - combined_radius * combined_radius
                if c <= 0.0:
                    # Already inside combined radius -> penalize moving closer
                    if (px * rvx + py * rvy) > 0.0:
                        min_ttc = min(min_ttc, 0.08)
                    continue
                disc = b * b - 4.0 * a * c
                if disc >= 0.0:
                    t_hit = (-b - math.sqrt(disc)) / (2.0 * a)
                    if 0.0 < t_hit < time_horizon:
                        min_ttc = min(min_ttc, t_hit)
                        if t_hit < 0.35:
                            collision_imminent = True

            if collision_imminent:
                continue

            dev_cost = math.hypot(vx - v_pref_x, vy - v_pref_y)
            smooth_cost = 0.18 * math.hypot(vx - cur_vx, vy - cur_vy)
            ttc_cost = (1.45 / max(0.12, min_ttc)) if min_ttc < time_horizon else 0.0
            total = dev_cost + smooth_cost + ttc_cost

            if total < best_cost:
                best_cost = total
                best_vx, best_vy = vx, vy

    out_yaw = math.atan2(best_vy, best_vx) if math.hypot(best_vx, best_vy) > 0.04 else ryaw
    return best_vx, best_vy, out_yaw
