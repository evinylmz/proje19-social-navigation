#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for campus_social_nav_core algorithms."""

import math
import os
import sys
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "src", "campus_social_nav", "src"))

from campus_social_nav_core.behavior_tree import (
    CampusDeliveryBlackboard,
    Status,
    build_campus_behavior_tree,
)
from campus_social_nav_core.metrics import EpisodeMetricsTracker
from campus_social_nav_core.prediction import (
    BayesianIntentInferencer,
    predict_sfm_trajectories,
)
from campus_social_nav_core.proxemics import (
    asymmetric_gaussian_cost,
    compute_social_velocity_scale,
    total_social_cost,
)
from campus_social_nav_core.rvo import compute_rvo_velocity
from campus_social_nav_core.tracking import (
    MultiHumanTracker,
    StableIdAssigner,
    detect_f_formations,
    extract_lidar_person_clusters,
)


class TestSocialNavigationCore(unittest.TestCase):
    def test_kalman_tracker_and_f_formation(self):
        tracker = MultiHumanTracker()
        dets = [
            {"id": 1, "x": 5.0, "y": 0.6, "vx": 0.0, "vy": 0.0, "yaw": -1.57},
            {"id": 2, "x": 5.0, "y": -0.6, "vx": 0.0, "vy": 0.0, "yaw": 1.57},
        ]
        tracked = tracker.step(dets, 0.1)
        self.assertEqual(len(tracked), 2)
        groups = detect_f_formations(tracked)
        self.assertEqual(len(groups), 1)
        self.assertAlmostEqual(groups[0]["cx"], 5.0, places=2)
        self.assertAlmostEqual(groups[0]["cy"], 0.0, places=2)

    def test_asymmetric_gaussian_front_greater_than_back(self):
        walking_human = {"x": 0.0, "y": 0.0, "yaw": 0.0, "speed": 0.9}
        front_cost = asymmetric_gaussian_cost(1.0, 0.0, walking_human)
        back_cost = asymmetric_gaussian_cost(-1.0, 0.0, walking_human)
        self.assertGreater(front_cost, back_cost)

    def test_bayesian_intent_and_sfm_rollout(self):
        inferencer = BayesianIntentInferencer()
        door_walker = [{"id": 1, "x": 9.0, "y": -3.1, "vx": 0.0, "vy": 0.65, "speed": 0.65, "yaw": 1.57}]
        intents = inferencer.infer(door_walker, [], (6.5, -0.8, 0.0))
        self.assertEqual(intents[1]["top_intent"], "DOORWAY_CROSSING")

        trajs = predict_sfm_trajectories(door_walker, intents, (6.5, -0.8, 0.0), horizon_sec=2.0, dt=0.2)
        self.assertEqual(len(trajs[1]), 10)
        self.assertGreater(trajs[1][-1][1], -3.1)

    def test_sfm_projects_through_robotics_lab_door_both_ways(self):
        intents = {1: {"top_intent": "DOORWAY_CROSSING"}}
        robot = (5.0, 0.0, 0.0)

        entering = [{"id": 1, "x": 17.0, "y": 1.2, "vx": 0.0, "vy": 0.6, "speed": 0.6, "yaw": 1.57}]
        trajs = predict_sfm_trajectories(entering, intents, robot, horizon_sec=2.0, dt=0.2)
        self.assertGreater(trajs[1][-1][1], 2.0)

        leaving = [{"id": 1, "x": 17.0, "y": 3.0, "vx": 0.0, "vy": -0.6, "speed": 0.6, "yaw": -1.57}]
        trajs = predict_sfm_trajectories(leaving, intents, robot, horizon_sec=2.0, dt=0.2)
        self.assertLess(trajs[1][-1][1], 2.0)

    def test_sfm_keeps_direction_after_stepping_through_door(self):
        # Just left the Dean's office (door y=-2.0) and is walking into the corridor
        intents = {1: {"top_intent": "DOORWAY_CROSSING"}}
        stepped_out = [{"id": 1, "x": 9.0, "y": -1.25, "vx": 0.0, "vy": 0.62, "speed": 0.62, "yaw": 1.57}]
        trajs = predict_sfm_trajectories(stepped_out, intents, (5.0, 0.5, 0.0), horizon_sec=1.8, dt=0.2)
        self.assertGreater(trajs[1][-1][1], -1.25)

    def test_stable_ids_survive_dropped_track(self):
        assigner = StableIdAssigner()
        first, second = assigner.assign([{"x": 5.0, "y": 0.0}, {"x": 10.0, "y": 0.0}])
        self.assertNotEqual(first, second)
        # First person disappears: the second keeps their ID although their list position shifts
        self.assertEqual(assigner.assign([{"x": 10.06, "y": 0.0}]), [second])
        # Someone new is not given the old ID
        ids = assigner.assign([{"x": 5.0, "y": 0.0}, {"x": 10.12, "y": 0.0}])
        self.assertEqual(ids[1], second)
        self.assertNotIn(ids[0], (first, second))

    def test_behavior_tree_urgent_preemption_and_doorway_yield(self):
        bb = CampusDeliveryBlackboard(initial_tasks=["east_hall"], mode="social")
        tree = build_campus_behavior_tree()

        # Normal delivery activation
        status = tree.tick(bb)
        self.assertEqual(status, Status.RUNNING)
        self.assertEqual(bb.active_task_name, "east_hall")

        # Urgent task preemption
        bb.pending_urgent_task = "dean_office"
        tree.tick(bb)
        self.assertEqual(bb.active_task_name, "dean_office")
        self.assertIn("east_hall", bb.task_queue)

        # Narrow doorway yielding when human crosses Dean's Office doorway
        bb.robot_pose = (8.2, -1.2, -1.57)
        bb.tracked_humans = [{"id": 1, "x": 9.0, "y": -2.3, "speed": 0.6, "yaw": 1.57}]
        bb.intents = {1: {"top_intent": "DOORWAY_CROSSING"}}
        tree.tick(bb)
        self.assertIsNotNone(bb.yield_target_xy)
        self.assertIn("GECIS ONCELIGI", bb.hri_message)

    def test_metrics_tracker_counts_violations_and_groups(self):
        m = EpisodeMetricsTracker("S2", "geometric_baseline", (0.0, 0.0), 10.0)
        humans = [{"id": 1, "x": 1.0, "y": 0.25, "speed": 0.0, "yaw": -1.57}]
        groups = [{"members": [1, 2], "cx": 1.0, "cy": 0.0, "radius": 0.8}]
        m.update(0.5, (1.0, 0.0, 0.0), (0.5, 0.0), humans, groups, instant_social_cost=0.8)
        summary = m.summary(goal_reached=True)
        self.assertGreater(summary["intimate_violation_s"], 0.0)
        self.assertEqual(summary["group_intrusions"], 1)

    def test_velocity_regulator_scales_down_near_human(self):
        humans = [{"id": 1, "x": 0.85, "y": 0.0, "speed": 0.5, "yaw": 0.0}]
        scale = compute_social_velocity_scale((0.0, 0.0, 0.0), humans)
        self.assertLess(scale, 0.85)
        self.assertEqual(total_social_cost(0.5, 0.0, humans, [], mode="geometric_baseline"), 0.0)

    def test_rvo_avoids_head_on_pedestrian(self):
        humans = [{"id": 1, "x": 2.0, "y": 0.0, "vx": -0.6, "vy": 0.0, "speed": 0.6, "yaw": 3.14}]
        vx, vy, _ = compute_rvo_velocity(
            (0.0, 0.0, 0.0),
            (0.6, 0.0),
            (6.0, 0.0),
            humans,
            wall_dist_fn=lambda px, py: 2.0 - abs(py),
        )
        self.assertGreater(vx, 0.1)
        self.assertGreater(abs(vy), 0.05)

    def test_lidar_person_clustering_accepts_person_rejects_wall(self):
        # 180 rays over [-pi/2, pi/2]
        n = 180
        amin = -math.pi / 2.0
        ainc = math.pi / n
        ranges = [float("inf")] * n
        # Person cylinder (~0.32m wide) at x=2.5m, y=0.0m (angles near 0 -> indices 87..93)
        for idx in range(87, 94):
            ranges[idx] = 2.5
        # Long flat wall (>2.0m wide) at indices 15..55
        for idx in range(15, 56):
            ang = amin + idx * ainc
            ranges[idx] = 1.8 / max(0.2, abs(math.sin(ang)))

        clusters = extract_lidar_person_clusters(ranges, amin, ainc)
        self.assertEqual(len(clusters), 1)
        self.assertAlmostEqual(clusters[0][0], 2.5, delta=0.15)
        self.assertAlmostEqual(clusters[0][1], 0.0, delta=0.15)


if __name__ == "__main__":
    unittest.main()

