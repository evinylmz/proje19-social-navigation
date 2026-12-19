#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Cross-Platform Campus Social Navigation Simulator & Ablation Benchmark Runner.
Uses the exact same `campus_social_nav_core` modules as the ROS Noetic nodes!

Runs 4 Campus Scenarios x 3 Navigation Strategies:
  Scenarios:
    - S1_corridor_crowd   : Bi-directional class-change student flow + sudden stop
    - S2_student_groups   : Chatting student F-formations blocking direct centerline
    - S3_narrow_doorway   : Right-of-way encounter at 1.1m narrow Dean's Office door
    - S4_dynamic_replan   : Mid-mission urgent user delivery command preemption
  Strategies:
    - geometric_baseline  : M1 - Pure geometric obstacle avoidance (DWA-style)
    - isotropic_proxemics : M2 - Symmetric circular personal space inflation
    - social              : M3 - Asymmetric Gaussian + F-formation + SFM Intent + BT Yielding

Outputs:
  - results/experiment_summary.csv
  - results/plots/scenario_trajectories.svg
  - results/plots/tradeoff_comparison.svg
"""

import argparse
import csv
import math
import os
import random
import statistics
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "src", "campus_social_nav", "src"))

from campus_social_nav_core.behavior_tree import (
    CampusDeliveryBlackboard,
    build_campus_behavior_tree,
)
from campus_social_nav_core.metrics import EpisodeMetricsTracker
from campus_social_nav_core.prediction import (
    BayesianIntentInferencer,
    predict_sfm_trajectories,
)
from campus_social_nav_core.proxemics import (
    compute_social_velocity_scale,
    total_social_cost,
)
from campus_social_nav_core.rvo import compute_rvo_velocity
from campus_social_nav_core.tracking import MultiHumanTracker, detect_f_formations

# Campus Corridor Wall Segments (matching campus_corridor.world & campus_corridor_crowd.xml)
CAMPUS_WALLS = [
    (-2.0, 2.0, 16.3, 2.0),
    (17.7, 2.0, 22.0, 2.0),
    (-2.0, -2.0, 8.45, -2.0),
    (9.55, -2.0, 22.0, -2.0),
    (-2.0, -2.0, -2.0, 2.0),
    (22.0, -2.0, 22.0, 2.0),
    (6.0, -6.0, 6.0, -2.0),
    (12.0, -6.0, 12.0, -2.0),
    (6.0, -6.0, 12.0, -6.0),
    (14.0, 2.0, 14.0, 6.0),
    (20.0, 2.0, 20.0, 6.0),
    (14.0, 6.0, 20.0, 6.0),
]


def _dist_to_segment(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    denom = dx * dx + dy * dy
    if denom < 1e-9:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / denom))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def min_wall_distance(px, py):
    return min(_dist_to_segment(px, py, *w) for w in CAMPUS_WALLS)


def build_scenario(scenario_name):
    """Returns (start_pose, initial_tasks, optimal_len, sim_humans, urgent_trigger_step)."""
    if scenario_name == "S1_corridor_crowd":
        humans = [
            {"id": 1, "x": 6.8, "y": 0.05, "vx": -0.60, "vy": 0.0, "yaw": 3.14, "goal": (-1.0, 0.05), "speed_des": 0.60},
            {"id": 2, "x": 11.8, "y": -0.15, "vx": -0.62, "vy": 0.0, "yaw": 3.14, "goal": (-1.0, -0.15), "speed_des": 0.62},
            {"id": 3, "x": 15.6, "y": 0.10, "vx": -0.58, "vy": 0.0, "yaw": 3.14, "goal": (2.0, 0.10), "speed_des": 0.58, "sudden_stop_t": 8.5},
        ]
        return (0.0, 0.0, 0.0), ["east_hall"], 19.5, humans, None

    if scenario_name == "S2_student_groups":
        # Two F-formation chatting student groups straddling the direct path (gap ~1.30m -> baseline cuts right through!)
        humans = [
            # Group A chatting at x=7.2 (leaves clear 1.65m passing lane on North side)
            {"id": 1, "x": 7.2, "y": 0.35, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "goal": None, "speed_des": 0.0},
            {"id": 2, "x": 7.2, "y": -0.95, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "goal": None, "speed_des": 0.0},
            # Group B chatting at x=13.8 (leaves clear 1.65m passing lane on South side)
            {"id": 3, "x": 13.8, "y": 0.95, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "goal": None, "speed_des": 0.0},
            {"id": 4, "x": 13.8, "y": -0.35, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "goal": None, "speed_des": 0.0},
        ]
        return (0.0, -0.30, 0.0), ["east_hall"], 19.5, humans, None

    if scenario_name == "S3_narrow_doorway":
        # Robot starts in corridor heading into Dean's Office through 1.1m narrow doorway at (9.0, -2.0)
        # while a student inside Dean's Office walks out through the exact same narrow doorway!
        humans = [
            {"id": 1, "x": 9.02, "y": -4.1, "vx": 0.0, "vy": 0.62, "yaw": 1.57, "goal": (9.02, 0.9), "speed_des": 0.62},
            {"id": 2, "x": 13.0, "y": 0.5, "vx": -0.55, "vy": 0.0, "yaw": 3.14, "goal": (2.0, 0.5), "speed_des": 0.55},
        ]
        return (6.2, -0.9, 0.0), ["dean_office"], 6.2, humans, None

    # S4_dynamic_replan: Starts heading toward east_hall, receives urgent command to robotics_lab at t=5.0s, then finishes east_hall!
    humans = [
        {"id": 1, "x": 8.5, "y": 0.58, "vx": 0.0, "vy": 0.0, "yaw": -1.57, "goal": None, "speed_des": 0.0},
        {"id": 2, "x": 8.5, "y": -0.78, "vx": 0.0, "vy": 0.0, "yaw": 1.57, "goal": None, "speed_des": 0.0},
        {"id": 3, "x": 15.2, "y": 0.2, "vx": -0.55, "vy": 0.0, "yaw": 3.14, "goal": (2.0, 0.2), "speed_des": 0.55},
    ]
    return (0.0, 0.0, 0.0), ["east_hall"], 24.5, humans, 50


def step_world_humans(humans, robot_pose, dt, sim_time):
    """Advances simulated campus pedestrians with gentle SFM wall/agent avoidance."""
    rx, ry, _ = robot_pose
    for h in humans:
        if h.get("sudden_stop_t") and sim_time >= h["sudden_stop_t"]:
            h["goal"] = None
            h["speed_des"] = 0.0

        if h["goal"] is None or h["speed_des"] <= 0.01:
            h["vx"] *= 0.6
            h["vy"] *= 0.6
            continue

        gx, gy = h["goal"]
        dx_g, dy_g = gx - h["x"], gy - h["y"]
        dg = math.hypot(dx_g, dy_g)
        if dg < 0.35:
            h["vx"], h["vy"] = 0.0, 0.0
            continue

        v_des_x = h["speed_des"] * (dx_g / dg)
        v_des_y = h["speed_des"] * (dy_g / dg)
        fx = (v_des_x - h["vx"]) / 0.5
        fy = (v_des_y - h["vy"]) / 0.5

        # Mild human avoidance of robot only when very close (realistic distracted pedestrian)
        dr = math.hypot(h["x"] - rx, h["y"] - ry)
        if 0.05 < dr < 1.15:
            rep = 1.35 * math.exp((0.50 - dr) / 0.28)
            fx += rep * ((h["x"] - rx) / dr)
            fy += rep * ((h["y"] - ry) / dr)

        h["vx"] += fx * dt
        h["vy"] += fy * dt
        spd = math.hypot(h["vx"], h["vy"])
        if spd > 1.1:
            h["vx"] *= 1.1 / spd
            h["vy"] *= 1.1 / spd
        nx = h["x"] + h["vx"] * dt
        ny = h["y"] + h["vy"] * dt
        if min_wall_distance(nx, ny) > 0.22:
            h["x"], h["y"] = nx, ny
        if spd > 0.08:
            h["yaw"] = math.atan2(h["vy"], h["vx"])


def compute_waypoint_subgoal(rx, ry, gx, gy):
    """Routes cleanly through campus doorways when target is inside or outside a room."""
    # Going into Dean's office (y < -2.0) from corridor (y >= -2.0)
    if gy < -2.05 and ry >= -2.05:
        if abs(rx - 9.0) > 0.35:
            return (9.0, -1.20)
        return (9.0, -2.65)
    # Leaving Dean's office (ry < -2.0) back to corridor (gy > -2.0)
    if gy > -1.95 and ry < -2.0:
        if abs(rx - 9.0) > 0.35:
            return (9.0, -2.65)
        return (9.0, -1.10)
    # Going into Robotics Lab (y > 2.0) from corridor (y <= 2.0)
    if gy > 2.05 and ry <= 2.05:
        if abs(rx - 17.0) > 0.40:
            return (17.0, 1.20)
        return (17.0, 2.75)
    # Leaving Robotics Lab (ry > 2.0) back to corridor (gy < 2.0)
    if gy < 1.95 and ry > 2.0:
        if abs(rx - 17.0) > 0.40:
            return (17.0, 2.75)
        return (17.0, 1.10)
    return (gx, gy)


def choose_local_planner_velocity(
    robot_pose,
    robot_vel,
    subgoal_xy,
    tracked_humans,
    groups,
    pred_trajs,
    mode,
):
    """
    DWA / TEB-inspired local trajectory rollout planner evaluating geometric clearance,
    progress to subgoal, smoothness, and mode-specific Proxemics/Group/Predicted social cost.
    """
    rx, ry, ryaw = robot_pose
    cur_vx, cur_vy = robot_vel
    cur_v = math.hypot(cur_vx, cur_vy)
    gx, gy = subgoal_xy

    max_v = 0.90
    if mode != "geometric_baseline":
        max_v *= compute_social_velocity_scale(robot_pose, tracked_humans)

    best_score = float("inf")
    best_cmd = (0.0, ryaw)

    desired_heading = math.atan2(gy - ry, gx - rx)
    # Differential drive turn-in-place when goal is behind the robot
    heading_err = (desired_heading - ryaw + math.pi) % (2.0 * math.pi) - math.pi
    if abs(heading_err) > 1.35:
        step_yaw = ryaw + (0.45 if heading_err > 0 else -0.45)
        return 0.08 * math.cos(step_yaw), 0.08 * math.sin(step_yaw), step_yaw

    heading_offsets = [i * 0.18 for i in range(-8, 9)]
    speed_fracs = [0.45, 0.75, 1.0]

    horizon_steps = 9
    sim_dt = 0.25

    for d_ang in heading_offsets:
        cand_yaw = desired_heading + d_ang
        yaw_change = abs((cand_yaw - ryaw + math.pi) % (2.0 * math.pi) - math.pi)
        if yaw_change > 1.55:
            continue

        for sf in speed_fracs:
            cand_v = max_v * sf
            sx, sy = rx, ry
            feasible = True
            max_social = 0.0
            accum_social = 0.0

            for step_i in range(1, horizon_steps + 1):
                sx += cand_v * math.cos(cand_yaw) * sim_dt
                sy += cand_v * math.sin(cand_yaw) * sim_dt

                w_dist = min_wall_distance(sx, sy)
                if w_dist < 0.26:
                    feasible = False
                    break

                for h in tracked_humans:
                    proj_scale = 0.20 if mode == "geometric_baseline" else 0.90
                    hx = h["x"] + h["vx"] * (step_i * sim_dt * proj_scale)
                    hy = h["y"] + h["vy"] * (step_i * sim_dt * proj_scale)
                    hd = math.hypot(sx - hx, sy - hy)
                    hard_r = 0.50 if mode == "geometric_baseline" else 0.62
                    if hd < hard_r:
                        feasible = False
                        break
                if not feasible:
                    break

                sc = total_social_cost(
                    sx, sy, tracked_humans, groups, pred_trajs, mode=mode
                )
                max_social = max(max_social, sc)
                accum_social += sc

            if not feasible:
                continue

            goal_dist = math.hypot(gx - sx, gy - sy)
            social_weight = (
                0.0
                if mode == "geometric_baseline"
                else (7.5 if mode == "isotropic_proxemics" else 11.5)
            )
            smooth_pen = 0.20 * abs(cand_v - cur_v) + 0.22 * yaw_change
            social_term = social_weight * (0.55 * (accum_social / horizon_steps) + 0.45 * max_social)

            score = 1.45 * goal_dist + social_term + smooth_pen
            if score < best_score:
                best_score = score
                best_cmd = (cand_v, cand_yaw)

    cand_v, cand_yaw = best_cmd
    return cand_v * math.cos(cand_yaw), cand_v * math.sin(cand_yaw), cand_yaw


def run_single_episode(
    scenario_name, mode_name, dt=0.1, max_steps=650, seed=None, pred_horizon_sec=2.4, pred_log=None
):
    """pred_horizon_sec: SFM prediction horizon of the social planner (<= 0 disables prediction).
    pred_log: optional list; receives (step_idx, tracked, intents, robot_pose) every step."""
    start_pose, init_tasks, opt_len, sim_humans, urgent_step = build_scenario(scenario_name)
    if seed is not None and seed > 0:
        rng = random.Random(1000 + seed)
        for h in sim_humans:
            h["x"] += rng.uniform(-0.14, 0.14)
            if h["speed_des"] > 0.05:
                h["speed_des"] *= rng.uniform(0.92, 1.08)
    rx, ry, ryaw = start_pose
    rvx, rvy = 0.0, 0.0

    tracker = MultiHumanTracker(gating_dist=1.4)
    inferencer = BayesianIntentInferencer()
    bb = CampusDeliveryBlackboard(initial_tasks=init_tasks, mode=mode_name)
    tree = build_campus_behavior_tree()
    metrics = EpisodeMetricsTracker(scenario_name, mode_name, (rx, ry), opt_len)

    robot_traj = [(rx, ry)]
    human_trajs = {h["id"]: [(h["x"], h["y"])] for h in sim_humans}
    goal_reached = False

    for step_idx in range(max_steps):
        sim_time = step_idx * dt
        if urgent_step is not None and step_idx == urgent_step:
            bb.pending_urgent_task = "robotics_lab"

        step_world_humans(sim_humans, (rx, ry, ryaw), dt, sim_time)
        dets = [
            {
                "id": h["id"],
                "x": h["x"],
                "y": h["y"],
                "vx": h["vx"],
                "vy": h["vy"],
                "yaw": h.get("yaw", math.atan2(h["vy"], h["vx"]) if math.hypot(h["vx"], h["vy"]) > 0.05 else 0.0),
            }
            for h in sim_humans
        ]
        tracked = tracker.step(dets, dt)
        groups = detect_f_formations(tracked)
        intents = inferencer.infer(tracked, groups, (rx, ry, ryaw))
        pred_trajs = (
            predict_sfm_trajectories(
                tracked, intents, (rx, ry, ryaw), walls=CAMPUS_WALLS, horizon_sec=pred_horizon_sec, dt=0.2
            )
            if mode_name == "social" and pred_horizon_sec > 0
            else None
        )
        if pred_log is not None:
            pred_log.append((step_idx, [dict(h) for h in tracked], dict(intents), (rx, ry, ryaw)))

        bb.robot_pose = (rx, ry, ryaw)
        bb.tracked_humans = tracked
        bb.intents = intents
        tree.tick(bb)

        if bb.active_goal_xy is None and not bb.task_queue:
            goal_reached = True
            break

        target_xy = bb.yield_target_xy or bb.active_goal_xy
        subgoal = compute_waypoint_subgoal(rx, ry, target_xy[0], target_xy[1])

        # Hold still cleanly if yielding spot is reached
        if bb.yield_target_xy is not None and math.hypot(rx - subgoal[0], ry - subgoal[1]) < 0.35:
            des_vx, des_vy, des_yaw = 0.0, 0.0, ryaw
        elif mode_name == "rvo_orca":
            des_vx, des_vy, des_yaw = compute_rvo_velocity(
                (rx, ry, ryaw), (rvx, rvy), subgoal, tracked, min_wall_distance
            )
        else:
            des_vx, des_vy, des_yaw = choose_local_planner_velocity(
                (rx, ry, ryaw), (rvx, rvy), subgoal, tracked, groups, pred_trajs, mode_name
            )

        # Low-pass actuator dynamics for smooth realistic motion
        rvx = 0.65 * rvx + 0.35 * des_vx
        rvy = 0.65 * rvy + 0.35 * des_vy
        rx += rvx * dt
        ry += rvy * dt
        if math.hypot(rvx, rvy) > 0.04:
            ryaw = math.atan2(rvy, rvx)
        else:
            ryaw = des_yaw

        inst_cost = total_social_cost(rx, ry, tracked, groups, pred_trajs, mode=mode_name)
        metrics.update(dt, (rx, ry, ryaw), (rvx, rvy), tracked, groups, inst_cost)

        robot_traj.append((rx, ry))
        for h in sim_humans:
            human_trajs[h["id"]].append((h["x"], h["y"]))

    return metrics.summary(goal_reached=goal_reached), robot_traj, human_trajs


def write_trajectories_svg(svg_path, episode_traces):
    """Generates a 2x2 publication-style vector SVG comparing M1, M2, M3 trajectories across S1-S4."""
    os.makedirs(os.path.dirname(svg_path), exist_ok=True)
    w, h = 1080, 620
    panels = [
        ("S1_corridor_crowd", "S1: Ders Cikisi Kalabalik Koridor", 20, 45),
        ("S2_student_groups", "S2: Sohbet Eden Ogrenci Gruplari (F-Formation)", 550, 45),
        ("S3_narrow_doorway", "S3: Dar Kapi (1.1m) Gecis Onceligi", 20, 330),
        ("S4_dynamic_replan", "S4: Anlik Acil Komut ve Yeniden Planlama", 550, 330),
    ]
    pw, ph = 505, 255
    x_min, x_max = -2.5, 22.5
    y_min, y_max = -6.5, 6.5

    def map_pt(px, py, ox, oy):
        sx = ox + (px - x_min) / (x_max - x_min) * pw
        sy = oy + ph - (py - y_min) / (y_max - y_min) * ph
        return round(sx, 1), round(sy, 1)

    colors = {
        "geometric_baseline": "#e03131",
        "rvo_orca": "#7048e8",
        "isotropic_proxemics": "#f08c00",
        "social": "#2b8a3e",
    }

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="Segoe UI, Arial, sans-serif">',
        '<rect width="100%" height="100%" fill="#f8f9fa"/>',
        '<text x="540" y="26" text-anchor="middle" font-size="17" font-weight="bold" fill="#212529">Kampus Hizmet Robotu — 4 Strateji Yorunge Karsilastirmasi (M1 DWA vs M2 RVO vs M3 Izotropik vs M4 Sosyal)</text>',
    ]

    for scen_key, title, ox, oy in panels:
        lines.append(f'<rect x="{ox}" y="{oy}" width="{pw}" height="{ph}" rx="6" fill="#ffffff" stroke="#dee2e6" stroke-width="1.5"/>')
        lines.append(f'<text x="{ox + 10}" y="{oy + 18}" font-size="13" font-weight="bold" fill="#343a40">{title}</text>')

        # Draw walls
        for x1, y1, x2, y2 in CAMPUS_WALLS:
            p1 = map_pt(x1, y1, ox, oy)
            p2 = map_pt(x2, y2, ox, oy)
            lines.append(f'<line x1="{p1[0]}" y1="{p1[1]}" x2="{p2[0]}" y2="{p2[1]}" stroke="#495057" stroke-width="2.5" stroke-linecap="round"/>')

        # Draw human paths (from social run)
        _, _, h_trajs = episode_traces[(scen_key, "social")]
        for h_pts in h_trajs.values():
            if len(h_pts) > 1:
                pts_str = " ".join(f"{map_pt(px, py, ox, oy)[0]},{map_pt(px, py, ox, oy)[1]}" for px, py in h_pts[::3])
                lines.append(f'<polyline points="{pts_str}" fill="none" stroke="#74c0fc" stroke-width="1.6" stroke-dasharray="3,3"/>')
            hx0, hy0 = map_pt(h_pts[0][0], h_pts[0][1], ox, oy)
            lines.append(f'<circle cx="{hx0}" cy="{hy0}" r="4.2" fill="#1c7ed6" opacity="0.85"/>')

        # Draw robot trajectories for all 4 modes
        for mode_key in ("geometric_baseline", "rvo_orca", "isotropic_proxemics", "social"):
            _, r_traj, _ = episode_traces[(scen_key, mode_key)]
            pts_str = " ".join(f"{map_pt(px, py, ox, oy)[0]},{map_pt(px, py, ox, oy)[1]}" for px, py in r_traj[::2])
            sw = "2.8" if mode_key == "social" else "2.0"
            dash = ' stroke-dasharray="6,4"' if mode_key == "geometric_baseline" else (' stroke-dasharray="3,3"' if mode_key == "rvo_orca" else "")
            lines.append(f'<polyline points="{pts_str}" fill="none" stroke="{colors[mode_key]}" stroke-width="{sw}"{dash}/>')

    # Legend
    ly = 606
    lines.append(f'<line x1="55" y1="{ly-4}" x2="85" y2="{ly-4}" stroke="#e03131" stroke-width="2.5" stroke-dasharray="6,4"/><text x="91" y="{ly}" font-size="11.5" fill="#212529">M1: Geometrik DWA</text>')
    lines.append(f'<line x1="235" y1="{ly-4}" x2="265" y2="{ly-4}" stroke="#7048e8" stroke-width="2.5" stroke-dasharray="3,3"/><text x="271" y="{ly}" font-size="11.5" fill="#212529">M2: RVO / ORCA</text>')
    lines.append(f'<line x1="405" y1="{ly-4}" x2="435" y2="{ly-4}" stroke="#f08c00" stroke-width="2.5"/><text x="441" y="{ly}" font-size="11.5" fill="#212529">M3: Izotropik Proxemics</text>')
    lines.append(f'<line x1="610" y1="{ly-4}" x2="640" y2="{ly-4}" stroke="#2b8a3e" stroke-width="3.0"/><text x="646" y="{ly}" font-size="11.5" fill="#212529">M4: Onerilen Sosyal Nav + BT</text>')
    lines.append(f'<circle cx="865" cy="{ly-4}" r="4.5" fill="#1c7ed6"/><text x="875" y="{ly}" font-size="11.5" fill="#212529">Insan / Grup</text>')
    lines.append("</svg>")

    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def write_tradeoff_svg(svg_path, summaries):
    """Generates grouped bar chart SVG comparing Comfort Violations vs Time-to-Goal across M1-M4."""
    os.makedirs(os.path.dirname(svg_path), exist_ok=True)
    modes = ["geometric_baseline", "rvo_orca", "isotropic_proxemics", "social"]
    labels = {
        "geometric_baseline": "M1: Geometrik DWA",
        "rvo_orca": "M2: RVO / ORCA",
        "isotropic_proxemics": "M3: Izotropik Proxemics",
        "social": "M4: Sosyal Nav + BT",
    }
    colors = {
        "geometric_baseline": "#e03131",
        "rvo_orca": "#7048e8",
        "isotropic_proxemics": "#f08c00",
        "social": "#2b8a3e",
    }

    agg = {}
    for m in modes:
        rows = [s for s in summaries if s["mode"] == m]
        agg[m] = {
            "avg_time": sum(r["time_to_goal_s"] for r in rows) / len(rows),
            "total_intimate": sum(r["intimate_violation_s"] for r in rows),
            "total_personal": sum(r["personal_violation_s"] for r in rows),
            "total_group": sum(r["group_intrusions"] for r in rows),
        }

    w, h = 980, 385
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" font-family="Segoe UI, Arial, sans-serif">',
        '<rect width="100%" height="100%" fill="#f8f9fa"/>',
        '<text x="490" y="28" text-anchor="middle" font-size="17" font-weight="bold" fill="#212529">Alternatif Navigasyon Stratejileri Trade-Off Analizi (M1 DWA vs M2 RVO vs M3 Izotropik vs M4 Sosyal)</text>',
    ]

    metrics_cfg = [
        ("avg_time", "Ort. Gorev Suresi (s)", 35.0, 35),
        ("total_intimate", "Mahrem Alan Ihlali &lt;0.45m (s)", max(1.0, max(agg[m]["total_intimate"] for m in modes) * 1.2), 270),
        ("total_personal", "Kisisel Alan Ihlali &lt;1.2m (s)", max(2.0, max(agg[m]["total_personal"] for m in modes) * 1.2), 505),
        ("total_group", "Grup (F-Formation) Ihlali (adet)", max(2.0, max(agg[m]["total_group"] for m in modes) + 1.0), 740),
    ]

    for key, title, max_val, ox in metrics_cfg:
        pw, ph, oy = 205, 250, 55
        lines.append(f'<rect x="{ox}" y="{oy}" width="{pw}" height="{ph}" rx="6" fill="#ffffff" stroke="#dee2e6" stroke-width="1.5"/>')
        lines.append(f'<text x="{ox + pw/2}" y="{oy + 22}" text-anchor="middle" font-size="12" font-weight="bold" fill="#343a40">{title}</text>')
        base_y = oy + ph - 28
        max_bar_h = ph - 72
        for idx, m in enumerate(modes):
            val = agg[m][key]
            bh = max(3.0, (val / max_val) * max_bar_h)
            bx = ox + 17 + idx * 45
            by = base_y - bh
            lines.append(f'<rect x="{bx}" y="{by:.1f}" width="32" height="{bh:.1f}" rx="4" fill="{colors[m]}"/>')
            val_txt = f"{int(val)}" if key == "total_group" else f"{val:.1f}"
            lines.append(f'<text x="{bx + 16}" y="{by - 6:.1f}" text-anchor="middle" font-size="10.5" font-weight="bold" fill="#212529">{val_txt}</text>')
            lines.append(f'<text x="{bx + 16}" y="{base_y + 15}" text-anchor="middle" font-size="11" fill="#495057">M{idx+1}</text>')

    ly = 350
    for idx, m in enumerate(modes):
        lx = 85 + idx * 215
        lines.append(f'<rect x="{lx}" y="{ly-10}" width="14" height="14" rx="3" fill="{colors[m]}"/>')
        lines.append(f'<text x="{lx + 20}" y="{ly+1}" font-size="12" fill="#212529">{labels[m]}</text>')
    lines.append("</svg>")

    with open(svg_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5, help="Monte Carlo trials per (scenario, mode)")
    args = parser.parse_args()

    scenarios = [
        "S1_corridor_crowd",
        "S2_student_groups",
        "S3_narrow_doorway",
        "S4_dynamic_replan",
    ]
    modes = ["geometric_baseline", "rvo_orca", "isotropic_proxemics", "social"]

    summaries = []
    stats_rows = []
    traces = {}

    print("=" * 88)
    print("CAMPUS HUMAN-AWARE SOCIAL NAVIGATION — ABLATION & TRADE-OFF BENCHMARK")
    print("=" * 88)

    for scen in scenarios:
        for mode in modes:
            seed_runs = []
            for s_idx in range(max(1, args.seeds)):
                summary, r_traj, h_trajs = run_single_episode(scen, mode, seed=s_idx)
                seed_runs.append(summary)
                if s_idx == 0:
                    summaries.append(summary)
                    traces[(scen, mode)] = (summary, r_traj, h_trajs)

            t_vals = [r["time_to_goal_s"] for r in seed_runs]
            d_vals = [r["min_human_dist_m"] for r in seed_runs]
            i_vals = [r["intimate_violation_s"] for r in seed_runs]
            p_vals = [r["personal_violation_s"] for r in seed_runs]
            g_vals = [r["group_intrusions"] for r in seed_runs]

            stats_rows.append({
                "scenario": scen,
                "mode": mode,
                "trials": len(seed_runs),
                "time_mean_s": round(statistics.mean(t_vals), 2),
                "time_std_s": round(statistics.pstdev(t_vals), 2),
                "dmin_mean_m": round(statistics.mean(d_vals), 3),
                "dmin_std_m": round(statistics.pstdev(d_vals), 3),
                "intimate_mean_s": round(statistics.mean(i_vals), 2),
                "intimate_std_s": round(statistics.pstdev(i_vals), 2),
                "personal_mean_s": round(statistics.mean(p_vals), 2),
                "group_intrusions_mean": round(statistics.mean(g_vals), 2),
            })

            summary = summaries[-1]
            print(
                f"[{scen:18s} | {mode:19s}] "
                f"T={stats_rows[-1]['time_mean_s']:5.1f}±{stats_rows[-1]['time_std_s']:.2f}s | "
                f"d_min={stats_rows[-1]['dmin_mean_m']:.2f}m | "
                f"Intim={stats_rows[-1]['intimate_mean_s']:4.2f}s | "
                f"Grp={stats_rows[-1]['group_intrusions_mean']:.1f}"
            )

    results_dir = os.path.join(REPO_ROOT, "results")
    os.makedirs(results_dir, exist_ok=True)
    csv_path = os.path.join(results_dir, "experiment_summary.csv")
    fieldnames = ["timestamp"] + list(summaries[0].keys())
    ts = time.strftime("%Y-%m-%d %H:%M:%S")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in summaries:
            out = {"timestamp": ts}
            out.update(row)
            writer.writerow(out)

    stats_csv = os.path.join(results_dir, "experiment_summary_stats.csv")
    with open(stats_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(stats_rows[0].keys()))
        writer.writeheader()
        writer.writerows(stats_rows)

    traj_svg = os.path.join(results_dir, "plots", "scenario_trajectories.svg")
    trade_svg = os.path.join(results_dir, "plots", "tradeoff_comparison.svg")
    write_trajectories_svg(traj_svg, traces)
    write_tradeoff_svg(trade_svg, summaries)
    print("-" * 88)
    print("Saved CSV   ->", csv_path)
    print("Saved Stats ->", stats_csv)
    print("Saved Plot1 ->", traj_svg)
    print("Saved Plot2 ->", trade_svg)


if __name__ == "__main__":
    main()
