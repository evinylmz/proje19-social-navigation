# -*- coding: utf-8 -*-
"""
IP-4: Behavior Tree Engine & Campus Service Robot Task / HRI Planner.
Handles multi-stop document delivery, urgent user task preemption, narrow doorway
right-of-way yielding, and HRI status signaling.
"""

from collections import deque
import math


class Status:
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class Node:
    def tick(self, bb):
        raise NotImplementedError


class Selector(Node):
    """Fallback / Priority Selector: succeeds on first child that returns SUCCESS or RUNNING."""

    def __init__(self, name, children):
        self.name = name
        self.children = children

    def tick(self, bb):
        for child in self.children:
            status = child.tick(bb)
            if status != Status.FAILURE:
                return status
        return Status.FAILURE


class Sequence(Node):
    """Sequence: runs children in order until one returns FAILURE or RUNNING."""

    def __init__(self, name, children):
        self.name = name
        self.children = children

    def tick(self, bb):
        for child in self.children:
            status = child.tick(bb)
            if status != Status.SUCCESS:
                return status
        return Status.SUCCESS


class Condition(Node):
    def __init__(self, name, fn):
        self.name = name
        self.fn = fn

    def tick(self, bb):
        return Status.SUCCESS if self.fn(bb) else Status.FAILURE


class Action(Node):
    def __init__(self, name, fn):
        self.name = name
        self.fn = fn

    def tick(self, bb):
        return self.fn(bb)


CAMPUS_LOCATIONS = {
    "mail_room": (0.0, 0.0),
    "student_affairs": (4.0, 0.8),
    "dean_office": (9.0, -4.3),
    "robotics_lab": (17.0, 4.2),
    "east_hall": (19.5, -0.4),
}


class CampusDeliveryBlackboard:
    def __init__(self, initial_tasks=None, mode="social"):
        self.mode = mode
        self.task_queue = deque(initial_tasks or ["east_hall"])
        self.active_task_name = None
        self.active_goal_xy = None
        self.pending_urgent_task = None
        self.robot_pose = (0.0, 0.0, 0.0)
        self.tracked_humans = []
        self.intents = {}
        self.yield_target_xy = None
        self.hri_message = "HAZIR: Gorev bekleniyor"
        self.completed_tasks = []


def _has_urgent_task(bb):
    return bb.pending_urgent_task is not None


def _apply_urgent_preemption(bb):
    urgent_target = bb.pending_urgent_task
    bb.pending_urgent_task = None
    if bb.active_task_name and bb.active_task_name != urgent_target:
        bb.task_queue.appendleft(bb.active_task_name)
    bb.active_task_name = urgent_target
    bb.active_goal_xy = CAMPUS_LOCATIONS[urgent_target]
    bb.hri_message = f"ACIL KOMUT ALINDI -> Rota '{urgent_target}' hedefine guncellendi"
    return Status.SUCCESS


def _is_narrow_doorway_conflict(bb):
    if bb.mode != "social" or bb.active_goal_xy is None:
        bb.yield_target_xy = None
        return False

    rx, ry, _ = bb.robot_pose
    # Check Dean's Office narrow doorway at (9.0, -2.0), width 1.1m
    door_x, door_y = 9.0, -2.0
    robot_near_door = math.hypot(rx - door_x, ry - door_y) < 3.0 and (
        bb.active_goal_xy[1] < -2.2 or ry < -2.2
    )
    if not robot_near_door:
        bb.yield_target_xy = None
        return False

    for h in bb.tracked_humans:
        d_door = math.hypot(h["x"] - door_x, h["y"] - door_y)
        intent = bb.intents.get(h["id"], {}).get("top_intent", "WALKING")
        # Human is inside or actively crossing the narrow doorway toward corridor
        if d_door < 2.2 and (intent == "DOORWAY_CROSSING" or abs(h["x"] - door_x) < 0.85):
            # Pull aside in the corridor (or inside room) to let the person exit cleanly
            bb.yield_target_xy = (7.4, -1.0) if ry >= -1.8 else (7.6, -3.2)
            return True

    bb.yield_target_xy = None
    return False


def _yield_and_signal_hri(bb):
    bb.hri_message = "GECIS ONCELIGI: Dar kapida insana yol veriliyor (Lutfen geciniz)"
    return Status.RUNNING


def _has_active_or_queued_task(bb):
    if bb.active_goal_xy is not None:
        return True
    if bb.task_queue:
        nxt = bb.task_queue.popleft()
        bb.active_task_name = nxt
        bb.active_goal_xy = CAMPUS_LOCATIONS[nxt]
        return True
    return False


def _execute_delivery_step(bb):
    rx, ry, _ = bb.robot_pose
    gx, gy = bb.active_goal_xy
    dist = math.hypot(gx - rx, gy - ry)
    if dist <= 0.45:
        finished = bb.active_task_name
        bb.completed_tasks.append(finished)
        if bb.task_queue:
            nxt = bb.task_queue.popleft()
            bb.active_task_name = nxt
            bb.active_goal_xy = CAMPUS_LOCATIONS[nxt]
            bb.hri_message = f"TESLIMAT TAMAMLANDI ({finished}) -> Siradaki hedef: {nxt}"
            return Status.RUNNING
        bb.hri_message = f"TESLIMAT TAMAMLANDI: {finished}"
        bb.active_task_name = None
        bb.active_goal_xy = None
        return Status.SUCCESS

    bb.hri_message = f"GOREV YURUTULUYOR -> Hedef: {bb.active_task_name} ({dist:.1f}m)"
    return Status.RUNNING


def _idle_action(bb):
    bb.hri_message = "TUM TESLIMATLAR TAMAMLANDI -> Bekleme modunda"
    return Status.SUCCESS


def build_campus_behavior_tree():
    """Constructs the reactive hierarchical Behavior Tree for the campus service robot."""
    return Selector(
        "CampusServiceRoot",
        [
            Sequence(
                "UrgentPreemptionBranch",
                [
                    Condition("HasUrgentCommand", _has_urgent_task),
                    Action("PreemptAndReplan", _apply_urgent_preemption),
                ],
            ),
            Sequence(
                "NarrowDoorwayRightOfWayBranch",
                [
                    Condition("IsNarrowDoorOccupiedByHuman", _is_narrow_doorway_conflict),
                    Action("YieldAtSafeSpotAndSignalHRI", _yield_and_signal_hri),
                ],
            ),
            Sequence(
                "ActiveDeliveryBranch",
                [
                    Condition("HasDeliveryTask", _has_active_or_queued_task),
                    Action("NavigateSociallyToTarget", _execute_delivery_step),
                ],
            ),
            Action("IdleAtStation", _idle_action),
        ],
    )
