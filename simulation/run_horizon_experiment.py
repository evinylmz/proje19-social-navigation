#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IP-2 prediction horizon experiment (SFM trajectory prediction).

Part A - prediction accuracy vs. horizon:
    Every tracker step of the S1-S4 episodes (social mode) is predicted with the SFM
    rollout up to the longest horizon and compared to where the simulated pedestrians
    actually went. ADE / FDE are reported per horizon, next to a constant-velocity (CV)
    baseline. Humans that are standing still the whole time are excluded from the
    "moving" rows so that they do not dilute the error.

Part B - effect on navigation:
    The social planner is run with different prediction horizons (0 = no prediction)
    and the usual comfort / efficiency metrics are recorded.

Outputs:
    results/horizon_prediction_accuracy.csv
    results/horizon_navigation_effect.csv
"""

import argparse
import csv
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import run_standalone_sim as sim  # noqa: E402  (also puts campus_social_nav_core on sys.path)
from campus_social_nav_core.prediction import predict_sfm_trajectories  # noqa: E402

SCENARIOS = ["S1_corridor_crowd", "S2_student_groups", "S3_narrow_doorway", "S4_dynamic_replan"]
SIM_DT = 0.1
PRED_DT = 0.2
ACCURACY_HORIZONS = [0.6, 1.2, 1.8, 2.4, 3.0, 4.0]
NAV_HORIZONS = [0.0, 0.6, 1.2, 1.8, 2.4, 3.0, 4.0]
MOVING_SPEED = 0.15  # m/s, a person counts as moving at this tracked speed


def match_ids(tracked, human_trajs, idx):
    """Tracker IDs are its own; map each to the simulated person nearest to it at sample idx."""
    mapping = {}
    for h in tracked:
        best, best_d = None, 0.5
        for sid, traj in human_trajs.items():
            d = math.hypot(traj[idx][0] - h["x"], traj[idx][1] - h["y"])
            if d < best_d:
                best, best_d = sid, d
        if best is not None:
            mapping[h["id"]] = best
    return mapping


def prediction_errors(seeds):
    """Returns {(scenario, subset, horizon): {'sfm': [ade, fde lists], 'cv': ...}}."""
    max_h = max(ACCURACY_HORIZONS)
    n_max = int(round(max_h / PRED_DT))
    stride = int(round(PRED_DT / SIM_DT))
    acc = {}

    for scen in SCENARIOS:
        for seed in range(seeds):
            log = []
            _, _, human_trajs = sim.run_single_episode(scen, "social", seed=seed, pred_log=log)
            for step_idx, tracked, intents, robot_pose in log:
                # human_trajs[sid][0] is the start; the state the tracker saw at step_idx is step_idx + 1
                now = step_idx + 1
                if now + n_max * stride >= len(next(iter(human_trajs.values()))):
                    break  # not enough recorded future left for the longest horizon
                mapping = match_ids(tracked, human_trajs, now)
                if not mapping:
                    continue
                preds = predict_sfm_trajectories(
                    tracked, intents, robot_pose, walls=sim.CAMPUS_WALLS, horizon_sec=max_h, dt=PRED_DT
                )
                for h in tracked:
                    sid = mapping.get(h["id"])
                    if sid is None:
                        continue
                    truth = human_trajs[sid]
                    if now + n_max * stride >= len(truth):
                        continue  # episode ended before the longest horizon: skip so all horizons share samples
                    subset = "moving" if h["speed"] >= MOVING_SPEED else "standing"
                    errs_sfm, errs_cv = [], []
                    for k in range(1, n_max + 1):
                        tx, ty = truth[now + k * stride]
                        px, py = preds[h["id"]][k - 1][:2]
                        cx, cy = h["x"] + h["vx"] * k * PRED_DT, h["y"] + h["vy"] * k * PRED_DT
                        errs_sfm.append(math.hypot(px - tx, py - ty))
                        errs_cv.append(math.hypot(cx - tx, cy - ty))
                    for hz in ACCURACY_HORIZONS:
                        n = int(round(hz / PRED_DT))
                        for sub in (subset, "all"):
                            for scen_key in (scen, "ALL"):
                                cell = acc.setdefault((scen_key, sub, hz), {"sfm": ([], []), "cv": ([], [])})
                                for model, errs in (("sfm", errs_sfm), ("cv", errs_cv)):
                                    cell[model][0].append(sum(errs[:n]) / n)
                                    cell[model][1].append(errs[n - 1])
    return acc


def navigation_effect(seeds):
    rows = []
    for scen in SCENARIOS:
        for hz in NAV_HORIZONS:
            runs = [sim.run_single_episode(scen, "social", seed=s, pred_horizon_sec=hz)[0] for s in range(seeds)]
            col = lambda key: [r[key] for r in runs]  # noqa: E731
            rows.append({
                "scenario": scen,
                "horizon_s": hz,
                "trials": len(runs),
                "goal_reached": sum(1 for r in runs if r.get("goal_reached", True)),
                "time_mean_s": round(statistics.mean(col("time_to_goal_s")), 2),
                "dmin_mean_m": round(statistics.mean(col("min_human_dist_m")), 3),
                "intimate_mean_s": round(statistics.mean(col("intimate_violation_s")), 2),
                "personal_mean_s": round(statistics.mean(col("personal_violation_s")), 2),
                "group_intrusions_mean": round(statistics.mean(col("group_intrusions")), 2),
            })
            r = rows[-1]
            print(f"[B] {scen:18s} H={hz:3.1f}s  T={r['time_mean_s']:5.1f}s  d_min={r['dmin_mean_m']:.2f}m  "
                  f"Intim={r['intimate_mean_s']:.2f}s  Pers={r['personal_mean_s']:.2f}s  Grp={r['group_intrusions_mean']:.1f}")
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5, help="Monte Carlo trials per scenario (and per horizon in part B)")
    args = parser.parse_args()
    results_dir = os.path.join(sim.REPO_ROOT, "results")
    os.makedirs(results_dir, exist_ok=True)

    acc = prediction_errors(args.seeds)
    acc_rows = []
    for (scen, sub, hz), cell in sorted(acc.items(), key=lambda kv: (kv[0][0] != "ALL", kv[0][0], kv[0][1], kv[0][2])):
        acc_rows.append({
            "scenario": scen,
            "subset": sub,
            "horizon_s": hz,
            "samples": len(cell["sfm"][0]),
            "sfm_ade_m": round(statistics.mean(cell["sfm"][0]), 3),
            "sfm_fde_m": round(statistics.mean(cell["sfm"][1]), 3),
            "cv_ade_m": round(statistics.mean(cell["cv"][0]), 3),
            "cv_fde_m": round(statistics.mean(cell["cv"][1]), 3),
        })
    for r in acc_rows:
        if r["scenario"] == "ALL" or r["subset"] == "moving":
            print(f"[A] {r['scenario']:18s} {r['subset']:8s} H={r['horizon_s']:3.1f}s n={r['samples']:5d}  "
                  f"SFM ADE/FDE={r['sfm_ade_m']:.3f}/{r['sfm_fde_m']:.3f}m  CV ADE/FDE={r['cv_ade_m']:.3f}/{r['cv_fde_m']:.3f}m")
    path_a = os.path.join(results_dir, "horizon_prediction_accuracy.csv")
    with open(path_a, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(acc_rows[0].keys()))
        w.writeheader()
        w.writerows(acc_rows)

    nav_rows = navigation_effect(args.seeds)
    path_b = os.path.join(results_dir, "horizon_navigation_effect.csv")
    with open(path_b, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(nav_rows[0].keys()))
        w.writeheader()
        w.writerows(nav_rows)

    print("Saved ->", path_a)
    print("Saved ->", path_b)


if __name__ == "__main__":
    main()
