# -*- coding: utf-8 -*-
"""
IP-2: Constant-Velocity 2D Kalman Filter Multi-Human Tracker & F-Formation Group Detector.
Pure-Python implementation compatible with both ROS Noetic (Python 3.8) and standalone simulation.
"""

import math


class KalmanHumanTrack:
    """Tracks a single person's 2D state [x, y, vx, vy] with a linear Kalman Filter."""

    def __init__(self, track_id, x, y, vx=0.0, vy=0.0):
        self.track_id = track_id
        self.state = [float(x), float(y), float(vx), float(vy)]
        # Diagonal-dominant 4x4 covariance matrix
        self.P = [
            [0.10, 0.0, 0.0, 0.0],
            [0.0, 0.10, 0.0, 0.0],
            [0.0, 0.0, 0.50, 0.0],
            [0.0, 0.0, 0.0, 0.50],
        ]
        self.yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.05 else 0.0
        self.missed_steps = 0

    def predict(self, dt):
        x, y, vx, vy = self.state
        self.state = [x + vx * dt, y + vy * dt, vx, vy]
        q_pos = 0.02 * dt
        q_vel = 0.15 * dt
        self.P[0][0] += dt * (2.0 * self.P[0][2] + dt * self.P[2][2]) + q_pos
        self.P[0][2] += dt * self.P[2][2]
        self.P[2][0] = self.P[0][2]
        self.P[1][1] += dt * (2.0 * self.P[1][3] + dt * self.P[3][3]) + q_pos
        self.P[1][3] += dt * self.P[3][3]
        self.P[3][1] = self.P[1][3]
        self.P[2][2] += q_vel
        self.P[3][3] += q_vel
        self.missed_steps += 1

    def update(self, meas_x, meas_y, meas_yaw=None):
        r_meas = 0.04  # Sensor position variance (m^2)
        # X-axis independent update
        s_x = self.P[0][0] + r_meas
        k0_x = self.P[0][0] / s_x
        k2_x = self.P[2][0] / s_x
        err_x = meas_x - self.state[0]

        # Y-axis independent update
        s_y = self.P[1][1] + r_meas
        k1_y = self.P[1][1] / s_y
        k3_y = self.P[3][1] / s_y
        err_y = meas_y - self.state[1]

        self.state[0] += k0_x * err_x
        self.state[2] += k2_x * err_x
        self.state[1] += k1_y * err_y
        self.state[3] += k3_y * err_y

        p00, p02, p22 = self.P[0][0], self.P[0][2], self.P[2][2]
        self.P[0][0] = (1.0 - k0_x) * p00
        self.P[0][2] = (1.0 - k0_x) * p02
        self.P[2][0] = self.P[0][2]
        self.P[2][2] = p22 - k2_x * p02

        p11, p13, p33 = self.P[1][1], self.P[1][3], self.P[3][3]
        self.P[1][1] = (1.0 - k1_y) * p11
        self.P[1][3] = (1.0 - k1_y) * p13
        self.P[3][1] = self.P[1][3]
        self.P[3][3] = p33 - k3_y * p13

        speed = math.hypot(self.state[2], self.state[3])
        if speed > 0.12:
            self.yaw = math.atan2(self.state[3], self.state[2])
        elif meas_yaw is not None:
            self.yaw = meas_yaw
        self.missed_steps = 0

    def as_dict(self):
        vx, vy = self.state[2], self.state[3]
        return {
            "id": self.track_id,
            "x": self.state[0],
            "y": self.state[1],
            "vx": vx,
            "vy": vy,
            "speed": math.hypot(vx, vy),
            "yaw": self.yaw,
        }


class MultiHumanTracker:
    """Nearest-neighbor multi-person Kalman tracker."""

    def __init__(self, gating_dist=1.2, max_missed=8):
        self.gating_dist = gating_dist
        self.max_missed = max_missed
        self.tracks = {}
        self._next_id = 1

    def step(self, detections, dt):
        """
        detections: list of dicts with keys {'x', 'y'} and optional {'id', 'yaw', 'vx', 'vy'}.
        Returns list of tracked human dicts.
        """
        for trk in self.tracks.values():
            trk.predict(dt)

        unmatched_dets = list(detections)
        matched_track_ids = set()

        # Match by explicit agent ID if provided (e.g., PedSim), else nearest Euclidean neighbor
        for det in list(unmatched_dets):
            det_id = det.get("id")
            if det_id is not None and det_id in self.tracks:
                self.tracks[det_id].update(det["x"], det["y"], det.get("yaw"))
                matched_track_ids.add(det_id)
                unmatched_dets.remove(det)

        for det in list(unmatched_dets):
            best_id, best_d = None, self.gating_dist
            for tid, trk in self.tracks.items():
                if tid in matched_track_ids:
                    continue
                d = math.hypot(det["x"] - trk.state[0], det["y"] - trk.state[1])
                if d < best_d:
                    best_d = d
                    best_id = tid
            if best_id is not None:
                self.tracks[best_id].update(det["x"], det["y"], det.get("yaw"))
                matched_track_ids.add(best_id)
            else:
                new_id = det.get("id") if det.get("id") is not None else self._next_id
                self._next_id = max(self._next_id + 1, int(new_id) + 1)
                self.tracks[new_id] = KalmanHumanTrack(
                    new_id,
                    det["x"],
                    det["y"],
                    det.get("vx", 0.0),
                    det.get("vy", 0.0),
                )
                if "yaw" in det:
                    self.tracks[new_id].yaw = det["yaw"]

        stale = [tid for tid, trk in self.tracks.items() if trk.missed_steps > self.max_missed]
        for tid in stale:
            del self.tracks[tid]

        return [trk.as_dict() for trk in self.tracks.values()]


class StableIdAssigner:
    """
    Gives people persistent IDs across frames by greedy nearest-neighbor matching.
    Needed because `/campus_robot/tracked_humans` (PoseArray) carries no track ID and list
    positions shift whenever a track is dropped.
    """

    def __init__(self, gating_dist=0.6):
        self.gating_dist = gating_dist
        self._last_xy = {}
        self._next_id = 1

    def assign(self, humans):
        """Returns a list of stable IDs, parallel to `humans`."""
        pairs = sorted(
            (math.hypot(h["x"] - x, h["y"] - y), idx, sid)
            for idx, h in enumerate(humans)
            for sid, (x, y) in self._last_xy.items()
        )
        ids = [None] * len(humans)
        used = set()
        for dist, idx, sid in pairs:
            if dist > self.gating_dist:
                break
            if ids[idx] is None and sid not in used:
                ids[idx] = sid
                used.add(sid)

        for idx in range(len(humans)):
            if ids[idx] is None:
                ids[idx] = self._next_id
                self._next_id += 1

        self._last_xy = {sid: (h["x"], h["y"]) for sid, h in zip(ids, humans)}
        return ids


def detect_f_formations(tracked_humans, max_member_dist=1.8, max_group_speed=0.25):
    """
    Kendon (1990) F-formation detector: clusters quasi-stationary humans who stand close
    together and face approximately toward their shared centroid (o-space).
    Returns list of dicts: {'members': [ids], 'cx': float, 'cy': float, 'radius': float}.
    """
    stationary = [h for h in tracked_humans if h["speed"] <= max_group_speed]
    used = set()
    groups = []

    for i, h1 in enumerate(stationary):
        if h1["id"] in used:
            continue
        cluster = [h1]
        for j, h2 in enumerate(stationary):
            if i == j or h2["id"] in used:
                continue
            if any(math.hypot(h2["x"] - m["x"], h2["y"] - m["y"]) <= max_member_dist for m in cluster):
                cluster.append(h2)

        if len(cluster) >= 2:
            cx = sum(m["x"] for m in cluster) / len(cluster)
            cy = sum(m["y"] for m in cluster) / len(cluster)
            # Check inward facing alignment toward o-space center
            inward_count = 0
            for m in cluster:
                to_center = math.atan2(cy - m["y"], cx - m["x"])
                ang_diff = abs((to_center - m["yaw"] + math.pi) % (2.0 * math.pi) - math.pi)
                if ang_diff <= 1.65:  # ~95 deg tolerance
                    inward_count += 1
            if inward_count >= len(cluster) - 1:
                max_r = max(math.hypot(m["x"] - cx, m["y"] - cy) for m in cluster)
                for m in cluster:
                    used.add(m["id"])
                groups.append({
                    "members": [m["id"] for m in cluster],
                    "cx": cx,
                    "cy": cy,
                    "radius": max(0.65, max_r + 0.25),
                })

    return groups


def extract_lidar_person_clusters(ranges, angle_min, angle_increment, max_range=6.5):
    """
    2D LiDAR Euclidean clustering for human torso/leg width (0.10m - 0.68m),
    rejecting long flat walls (>0.70m) and single-ray speckle noise.
    """
    pts = []
    for i, r in enumerate(ranges):
        if 0.22 < r < max_range and not math.isinf(r) and not math.isnan(r):
            ang = angle_min + i * angle_increment
            pts.append((r * math.cos(ang), r * math.sin(ang)))

    if not pts:
        return []

    clusters = []
    cur = [pts[0]]
    for pt in pts[1:]:
        if math.hypot(pt[0] - cur[-1][0], pt[1] - cur[-1][1]) < 0.22:
            cur.append(pt)
        else:
            clusters.append(cur)
            cur = [pt]
    clusters.append(cur)

    detections_local = []
    for cl in clusters:
        if len(cl) < 3:
            continue
        width = math.hypot(cl[-1][0] - cl[0][0], cl[-1][1] - cl[0][1])
        if 0.10 <= width <= 0.68:
            cx = sum(p[0] for p in cl) / len(cl)
            cy = sum(p[1] for p in cl) / len(cl)
            detections_local.append((cx, cy))
    return detections_local

