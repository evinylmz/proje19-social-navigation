#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Generates 2D ROS map_server PGM occupancy grid matching campus_corridor.world."""

import os

def generate_pgm(output_path):
    # Bounds: x in [-4.0, 24.0] (28m -> 560 px), y in [-8.0, 8.0] (16m -> 320 px) at 0.05m/px
    res = 0.05
    x_min, x_max = -4.0, 24.0
    y_min, y_max = -8.0, 8.0
    width = int(round((x_max - x_min) / res))
    height = int(round((y_max - y_min) / res))

    # 205 = unknown (outside), 254 = free (inside), 0 = occupied wall
    grid = [[205 for _ in range(width)] for _ in range(height)]

    def world_to_px(x, y):
        px = int(round((x - x_min) / res))
        py = height - 1 - int(round((y - y_min) / res))
        return px, py

    def fill_rect(x0, y0, x1, y1, val):
        px0, py1 = world_to_px(x0, y0)
        px1, py0 = world_to_px(x1, y1)
        for r in range(max(0, min(py0, py1)), min(height, max(py0, py1) + 1)):
            for c in range(max(0, min(px0, px1)), min(width, max(px0, px1) + 1)):
                grid[r][c] = val

    # Free interior spaces
    fill_rect(-2.0, -2.0, 22.0, 2.0, 254)   # Main corridor
    fill_rect(6.0, -6.0, 12.0, -2.0, 254)   # Dean's office
    fill_rect(14.0, 2.0, 20.0, 6.0, 254)    # Robotics lab

    # Walls (0.15m thick)
    t = 0.10
    fill_rect(-2.0 - t, 2.0 - t, 16.3, 2.0 + t, 0)       # North wall 1
    fill_rect(17.7, 2.0 - t, 22.0 + t, 2.0 + t, 0)       # North wall 2
    fill_rect(-2.0 - t, -2.0 - t, 8.45, -2.0 + t, 0)     # South wall 1
    fill_rect(9.55, -2.0 - t, 22.0 + t, -2.0 + t, 0)     # South wall 2
    fill_rect(-2.0 - t, -2.0 - t, -2.0 + t, 2.0 + t, 0)  # West cap
    fill_rect(22.0 - t, -2.0 - t, 22.0 + t, 2.0 + t, 0)  # East cap

    # Dean's Office walls
    fill_rect(6.0 - t, -6.0 - t, 6.0 + t, -2.0, 0)
    fill_rect(12.0 - t, -6.0 - t, 12.0 + t, -2.0, 0)
    fill_rect(6.0 - t, -6.0 - t, 12.0 + t, -6.0 + t, 0)

    # Robotics Lab walls
    fill_rect(14.0 - t, 2.0, 14.0 + t, 6.0 + t, 0)
    fill_rect(20.0 - t, 2.0, 20.0 + t, 6.0 + t, 0)
    fill_rect(14.0 - t, 6.0 - t, 20.0 + t, 6.0 + t, 0)

    # Bulletin kiosk obstacle
    fill_rect(12.8, 1.68, 14.2, 1.95, 0)

    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, "wb") as f:
        header = f"P5\n{width} {height}\n255\n".encode("ascii")
        f.write(header)
        for row in grid:
            f.write(bytes(row))

if __name__ == "__main__":
    out = os.path.join(os.path.dirname(__file__), "..", "assets", "maps", "campus_map.pgm")
    generate_pgm(os.path.abspath(out))
    print("Generated map:", os.path.abspath(out))

