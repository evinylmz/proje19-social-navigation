# -*- coding: utf-8 -*-
"""
IP-3: Proxemics Personal Space Models (Hall 1966, Kirby et al. 2009),
F-Formation Group Cost (Kendon 1990), and Social Velocity Regulation.
"""

import math


def asymmetric_gaussian_cost(px, py, human, amplitude=1.0):
    """
    Velocity-sensitive Asymmetric Gaussian personal space cost at query point (px, py).
    Elongates in front of a walking person and stays tighter behind/sides.
    """
    dx = px - human["x"]
    dy = py - human["y"]
    yaw = human["yaw"]
    speed = human.get("speed", 0.0)

    sigma_front = 0.90 + 0.65 * speed
    sigma_back = 0.72
    sigma_side = 0.78

    cos_h = math.cos(yaw)
    sin_h = math.sin(yaw)
    x_local = cos_h * dx + sin_h * dy
    y_local = -sin_h * dx + cos_h * dy

    sigma_x = sigma_front if x_local >= 0.0 else sigma_back
    exponent = -(
        (x_local * x_local) / (2.0 * sigma_x * sigma_x)
        + (y_local * y_local) / (2.0 * sigma_side * sigma_side)
    )
    return amplitude * math.exp(exponent)


def isotropic_proxemics_cost(px, py, human, sigma=0.90, amplitude=1.0):
    """M2 Ablation: Circular (isotropic) personal space inflation ignoring heading/speed."""
    d2 = (px - human["x"]) ** 2 + (py - human["y"]) ** 2
    return amplitude * math.exp(-d2 / (2.0 * sigma * sigma))


def group_o_space_cost(px, py, group, amplitude=1.35):
    """Penalizes cutting through the shared o-space center of an F-formation student group."""
    d2 = (px - group["cx"]) ** 2 + (py - group["cy"]) ** 2
    sigma_g = max(0.55, 0.72 * group["radius"])
    return amplitude * math.exp(-d2 / (2.0 * sigma_g * sigma_g))


def total_social_cost(px, py, tracked_humans, groups, predicted_trajs=None, mode="social"):
    """
    Computes combined social cost at (px, py) under strategy `mode`:
      - 'geometric_baseline': 0 extra social cost (only hard collision radius matters)
      - 'isotropic_proxemics': symmetric Gaussian around current human positions (no groups/prediction)
      - 'social': Asymmetric Gaussian + F-formation o-space + discounted future trajectory cost
    """
    if mode == "geometric_baseline":
        return 0.0

    if mode == "isotropic_proxemics":
        cost = 0.0
        for h in tracked_humans:
            cost = max(cost, isotropic_proxemics_cost(px, py, h, sigma=0.92, amplitude=1.0))
        return cost

    # Full 'social' mode
    cost = 0.0
    for h in tracked_humans:
        cost = max(cost, asymmetric_gaussian_cost(px, py, h, amplitude=1.0))

    for g in groups:
        cost = max(cost, group_o_space_cost(px, py, g, amplitude=1.30))

    if predicted_trajs:
        for h in tracked_humans:
            pts = predicted_trajs.get(h["id"], [])
            # Sample 3 future horizon steps (~0.6s, 1.2s, 1.8s)
            for step_idx in (2, 5, 8):
                if step_idx < len(pts):
                    fx, fy, fvx, fvy = pts[step_idx]
                    discount = 0.75 ** (step_idx // 2)
                    virt_h = {
                        "x": fx,
                        "y": fy,
                        "yaw": math.atan2(fvy, fvx) if math.hypot(fvx, fvy) > 0.08 else h["yaw"],
                        "speed": math.hypot(fvx, fvy),
                    }
                    cost = max(cost, discount * asymmetric_gaussian_cost(px, py, virt_h, amplitude=0.85))

    return cost


def compute_social_velocity_scale(
    robot_pose,
    tracked_humans,
    intimate_radius=0.45,
    personal_radius=1.05,
    human_body_radius=0.25,
    robot_radius=0.22,
):
    """
    Smoothly scales linear speed down when entering close personal space or approaching from behind.
    """
    rx, ry, _ = robot_pose
    min_surface_dist = float("inf")
    rear_approach_penalty = 1.0

    for h in tracked_humans:
        center_dist = math.hypot(rx - h["x"], ry - h["y"])
        surf_dist = max(0.0, center_dist - (human_body_radius + robot_radius))
        min_surface_dist = min(min_surface_dist, surf_dist)

        if surf_dist < 1.3 and h.get("speed", 0.0) > 0.15:
            rel_ang = math.atan2(ry - h["y"], rx - h["x"])
            diff = abs((rel_ang - h["yaw"] + math.pi) % (2.0 * math.pi) - math.pi)
            if diff > 2.1:
                rear_approach_penalty = min(rear_approach_penalty, 0.75)

    if min_surface_dist <= intimate_radius:
        base_scale = 0.45
    elif min_surface_dist < personal_radius:
        ratio = (min_surface_dist - intimate_radius) / (personal_radius - intimate_radius)
        base_scale = 0.55 + 0.45 * ratio
    else:
        base_scale = 1.0

    return max(0.40, min(1.0, base_scale * rear_approach_penalty))
