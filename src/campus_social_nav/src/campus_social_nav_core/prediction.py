# -*- coding: utf-8 -*-
"""
IP-2: Social Force Model (Helbing & Molnar, 1995) Trajectory Rollout
and Bayesian Human Intent Inference.
"""

import math

INTENT_LABELS = ("WALKING", "STOPPED_GROUP", "DOORWAY_CROSSING", "YIELDING_TO_ROBOT")

# Campus narrow doorway coordinates (x, y, width) and the y-targets used to project a
# crossing person to the corridor side or the room side of that door
CAMPUS_DOORWAYS = [
    {"name": "dean_office_door", "x": 9.0, "y": -2.0, "width": 1.10, "corridor_y": 0.3, "room_y": -3.2},
    {"name": "robotics_lab_door", "x": 17.0, "y": 2.0, "width": 1.40, "corridor_y": -0.3, "room_y": 3.2},
]


class BayesianIntentInferencer:
    """Maintains recursive Bayesian belief over discrete human intents."""

    def __init__(self):
        self.beliefs = {}

    def infer(self, tracked_humans, groups, robot_pose, doorways=None):
        """
        robot_pose: (rx, ry, ryaw)
        Returns dict mapping human_id -> {'top_intent': str, 'probs': dict}.
        """
        doorways = doorways if doorways is not None else CAMPUS_DOORWAYS
        group_member_ids = {mid for g in groups for mid in g["members"]}
        rx, ry, _ = robot_pose
        results = {}

        for h in tracked_humans:
            hid = h["id"]
            prior = self.beliefs.get(hid, [0.55, 0.20, 0.15, 0.10])
            # Mild temporal transition mixing (allows intent switching)
            mixed = [0.82 * p + 0.18 * 0.25 for p in prior]

            speed = h["speed"]
            dist_robot = math.hypot(h["x"] - rx, h["y"] - ry)

            # Check doorway proximity & velocity alignment toward doorway
            door_score = 0.1
            heading_to_door = False
            for d in doorways:
                dd = math.hypot(h["x"] - d["x"], h["y"] - d["y"])
                if dd < 2.6:
                    to_door = math.atan2(d["y"] - h["y"], d["x"] - h["x"])
                    ang = abs((to_door - h["yaw"] + math.pi) % (2.0 * math.pi) - math.pi)
                    if speed > 0.15 and (ang < 0.95 or dd < 0.9):
                        heading_to_door = True
                        door_score = max(door_score, 6.2 * (1.0 - dd / 3.2))

            # Likelihoods for (WALKING, STOPPED_GROUP, DOORWAY_CROSSING, YIELDING_TO_ROBOT)
            l_walk = (1.1 if heading_to_door else 2.6) if speed >= 0.25 else 0.35
            l_group = 4.0 if (hid in group_member_ids or speed < 0.12) else 0.25
            l_door = max(0.20, door_score)

            to_robot = math.atan2(ry - h["y"], rx - h["x"])
            facing_robot = abs((to_robot - h["yaw"] + math.pi) % (2.0 * math.pi) - math.pi) < 1.0
            if speed < 0.18 and dist_robot < 2.8 and hid not in group_member_ids and facing_robot:
                l_yield = 3.6
            else:
                l_yield = 0.20

            unnorm = [
                mixed[0] * l_walk,
                mixed[1] * l_group,
                mixed[2] * l_door,
                mixed[3] * l_yield,
            ]
            s = sum(unnorm) or 1.0
            post = [u / s for u in unnorm]
            self.beliefs[hid] = post

            best_idx = max(range(len(post)), key=lambda idx: post[idx])
            results[hid] = {
                "top_intent": INTENT_LABELS[best_idx],
                "probs": {INTENT_LABELS[i]: round(post[i], 3) for i in range(4)},
            }

        # Forget people who are no longer tracked
        self.beliefs = {hid: b for hid, b in self.beliefs.items() if hid in results}
        return results


def _segment_closest_point(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    denom = dx * dx + dy * dy
    if denom < 1e-9:
        return x1, y1
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / denom))
    return x1 + t * dx, y1 + t * dy


def predict_sfm_trajectories(
    tracked_humans,
    intents,
    robot_pose,
    walls=None,
    horizon_sec=3.0,
    dt=0.2,
):
    """
    Rolls out coupled Social Force Model (SFM) dynamics for all tracked humans over horizon_sec.
    Returns dict: human_id -> list of (x, y, vx, vy) predicted states.
    """
    steps = max(1, int(round(horizon_sec / dt)))
    walls = walls or []
    rx, ry, _ = robot_pose

    # Initialize rollout states
    sim_agents = []
    for h in tracked_humans:
        hid = h["id"]
        top_intent = intents.get(hid, {}).get("top_intent", "WALKING")
        # Desired velocity from current motion & inferred intent
        if top_intent in ("STOPPED_GROUP", "YIELDING_TO_ROBOT"):
            v_des_x, v_des_y = 0.0, 0.0
        elif top_intent == "DOORWAY_CROSSING":
            nearest_door = min(
                CAMPUS_DOORWAYS,
                key=lambda d: math.hypot(h["x"] - d["x"], h["y"] - d["y"]),
            )
            # Project across doorway normal, in the direction the person is crossing. Deciding by
            # side alone sends someone who has just stepped through back where they came from.
            room_side = nearest_door["room_y"] - nearest_door["y"]
            if abs(h["vy"]) > 0.15:
                entering = h["vy"] * room_side > 0.0
            else:
                entering = (h["y"] - nearest_door["y"]) * room_side <= 0.0
            target_y = nearest_door["room_y"] if entering else nearest_door["corridor_y"]
            ang = math.atan2(target_y - h["y"], nearest_door["x"] - h["x"])
            spd = max(0.55, h["speed"])
            v_des_x, v_des_y = spd * math.cos(ang), spd * math.sin(ang)
        else:
            spd = h["speed"]
            v_des_x, v_des_y = spd * math.cos(h["yaw"]), spd * math.sin(h["yaw"])

        sim_agents.append({
            "id": hid,
            "x": h["x"],
            "y": h["y"],
            "vx": h["vx"],
            "vy": h["vy"],
            "v_des_x": v_des_x,
            "v_des_y": v_des_y,
            "intent": top_intent,
        })

    trajectories = {a["id"]: [] for a in sim_agents}
    tau = 0.5
    a_soc, b_soc = 2.1, 0.35

    for _ in range(steps):
        forces = []
        for i, ag in enumerate(sim_agents):
            if ag["intent"] in ("STOPPED_GROUP", "YIELDING_TO_ROBOT"):
                forces.append((-2.0 * ag["vx"], -2.0 * ag["vy"]))
                continue

            fx = (ag["v_des_x"] - ag["vx"]) / tau
            fy = (ag["v_des_y"] - ag["vy"]) / tau

            # Inter-human repulsion
            for j, other in enumerate(sim_agents):
                if i == j:
                    continue
                dx = ag["x"] - other["x"]
                dy = ag["y"] - other["y"]
                dist = max(0.25, math.hypot(dx, dy))
                if dist < 2.5:
                    mag = a_soc * math.exp((0.55 - dist) / b_soc)
                    fx += mag * (dx / dist)
                    fy += mag * (dy / dist)

            # Mild robot repulsion (humans partially react unless distracted)
            dx_r = ag["x"] - rx
            dy_r = ag["y"] - ry
            dist_r = max(0.30, math.hypot(dx_r, dy_r))
            if dist_r < 2.0:
                mag_r = 1.2 * math.exp((0.55 - dist_r) / 0.35)
                fx += mag_r * (dx_r / dist_r)
                fy += mag_r * (dy_r / dist_r)

            # Wall repulsion
            for x1, y1, x2, y2 in walls:
                cx, cy = _segment_closest_point(ag["x"], ag["y"], x1, y1, x2, y2)
                wx, wy = ag["x"] - cx, ag["y"] - cy
                wdist = max(0.15, math.hypot(wx, wy))
                if wdist < 0.75:
                    mag_w = 3.0 * math.exp((0.28 - wdist) / 0.18)
                    fx += mag_w * (wx / wdist)
                    fy += mag_w * (wy / wdist)

            forces.append((fx, fy))

        for ag, (fx, fy) in zip(sim_agents, forces):
            ag["vx"] += fx * dt
            ag["vy"] += fy * dt
            spd = math.hypot(ag["vx"], ag["vy"])
            if spd > 1.35:
                ag["vx"] *= 1.35 / spd
                ag["vy"] *= 1.35 / spd
            ag["x"] += ag["vx"] * dt
            ag["y"] += ag["vy"] * dt
            trajectories[ag["id"]].append((ag["x"], ag["y"], ag["vx"], ag["vy"]))

    return trajectories

