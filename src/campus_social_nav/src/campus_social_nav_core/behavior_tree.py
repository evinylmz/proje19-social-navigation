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


# Narrow doorways the task planner waits at. Each door sits in a wall that runs along x.
# More doors (e.g. the Robotics Lab door at (17.0, 2.0)) can be listed here once their
# right-of-way behaviour has been checked in the Gazebo scenarios.
#   room_dir      : +1 if the room is on the +y side of the door wall, -1 if on the -y side
#   half_band     : lateral band around the door axis (half door width + 0.3 m margin)
#   corridor_spot : where the robot pulls aside in the corridor to let a person through
#   room_spot     : same, when the robot is inside the room
NARROW_DOORWAYS = [
    {
        "name": "dean_office_door", "x": 9.0, "y": -2.0, "width": 1.10, "room_dir": -1.0,
        "half_band": 0.85, "corridor_spot": (7.4, -1.0), "room_spot": (7.6, -3.2),
    },
]

# Narrow doorway right-of-way check
DOOR_NEAR_RADIUS = 3.0  # the robot checks a door when closer than this to its centre (m)
DOOR_INSIDE_DEPTH = 0.2  # robot/goal counts as inside the room beyond this depth (m)
DOOR_CONFLICT_RADIUS = 2.2  # people closer than this to the door centre are checked (m)
DOOR_GAP_RADIUS = 0.6  # a person standing this close to the door centre blocks it (m)
DOOR_MOVING_SPEED = 0.15  # below this a person counts as standing still (m/s)
DOOR_YIELD_TIMEOUT_S = 20.0  # longest uninterrupted wait at a door before moving on (s)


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
        # Time that passes between two ticks of the tree (the ROS node sets its own rate)
        self.tick_period_s = 0.1
        self.yield_timeout_s = DOOR_YIELD_TIMEOUT_S
        self.yield_elapsed_s = 0.0
        self.yield_given_up = None  # (door name, goal) the robot stopped waiting at
        self.urgent_task_name = None  # urgent delivery in progress (kept for HRI)


def _has_urgent_task(bb):
    return bb.pending_urgent_task is not None


def _apply_urgent_preemption(bb):
    urgent_target = bb.pending_urgent_task
    bb.pending_urgent_task = None
    # The urgent stop replaces a later visit to the same place instead of adding a second one
    for queued in [t for t in bb.task_queue if t == urgent_target]:
        bb.task_queue.remove(queued)
    if bb.active_task_name and bb.active_task_name != urgent_target:
        bb.task_queue.appendleft(bb.active_task_name)
    bb.active_task_name = urgent_target
    bb.active_goal_xy = CAMPUS_LOCATIONS[urgent_target]
    bb.urgent_task_name = urgent_target
    # A yield spot chosen for the old goal must not be driven to on the new one
    _reset_yield(bb)
    bb.hri_message = f"ACIL KOMUT ALINDI -> Rota '{urgent_target}' hedefine guncellendi"
    return Status.SUCCESS


def _is_narrow_doorway_conflict(bb):
    if bb.mode != "social" or bb.active_goal_xy is None:
        _reset_yield(bb)
        return False

    _, ry, _ = bb.robot_pose
    door = _door_to_pass(bb)
    if door is None:
        _reset_yield(bb)
        return False
    if bb.yield_given_up == (door["name"], bb.active_goal_xy):
        # Already waited the maximum time at this door for this goal: pass through it.
        bb.yield_target_xy = None
        return False

    # Side of the door wall the robot is on: +1 (y > door_y) or -1
    robot_side = 1.0 if ry >= door["y"] else -1.0
    for h in bb.tracked_humans:
        intent = bb.intents.get(h["id"], {}).get("top_intent", "WALKING")
        if _human_blocks_doorway(h, intent, door, robot_side):
            bb.yield_elapsed_s += bb.tick_period_s
            if bb.yield_elapsed_s > bb.yield_timeout_s:
                # Somebody keeps standing in the doorway (or is waiting for the robot):
                # stop waiting so neither side is stuck forever.
                bb.yield_given_up = (door["name"], bb.active_goal_xy)
                bb.yield_elapsed_s = 0.0
                bb.yield_target_xy = None
                return False
            # Pull aside in the corridor (or inside room) to let the person exit cleanly
            robot_depth = (ry - door["y"]) * door["room_dir"]
            in_corridor = robot_depth <= -DOOR_INSIDE_DEPTH
            bb.yield_target_xy = door["corridor_spot"] if in_corridor else door["room_spot"]
            return True

    bb.yield_elapsed_s = 0.0
    bb.yield_target_xy = None
    return False


def _reset_yield(bb):
    bb.yield_target_xy = None
    bb.yield_elapsed_s = 0.0
    bb.yield_given_up = None


def _door_to_pass(bb):
    """Returns the narrow doorway the robot is about to pass through, or None.

    The robot only needs a doorway if it still has to pass through it: going into the room
    from the corridor or leaving the room. Once inside with the goal inside, there is
    nothing to wait for, and pulling back would keep the delivery from finishing.
    """
    rx, ry, _ = bb.robot_pose
    gx, gy = bb.active_goal_xy
    for door in NARROW_DOORWAYS:
        if math.hypot(rx - door["x"], ry - door["y"]) >= DOOR_NEAR_RADIUS:
            continue
        robot_inside = (ry - door["y"]) * door["room_dir"] > DOOR_INSIDE_DEPTH
        goal_inside = (gy - door["y"]) * door["room_dir"] > DOOR_INSIDE_DEPTH
        if robot_inside != goal_inside:
            return door
    return None


def _human_blocks_doorway(h, intent, door, robot_side):
    """True if this person is using the doorway in a way the robot has to wait for.

    The door wall runs along x, so the door normal is the y axis.
    """
    door_x, door_y = door["x"], door["y"]
    d_door = math.hypot(h["x"] - door_x, h["y"] - door_y)
    crossing = intent == "DOORWAY_CROSSING"
    # Human is inside or actively crossing the narrow doorway
    if d_door >= DOOR_CONFLICT_RADIUS or not (crossing or abs(h["x"] - door_x) < door["half_band"]):
        return False

    speed = max(0.0, h.get("speed", 0.0))
    if speed < DOOR_MOVING_SPEED:
        # Someone standing still (at a desk, chatting, or waiting for the robot to pass)
        # only blocks the passage when standing in the door gap itself.
        return crossing or d_door < DOOR_GAP_RADIUS

    v_normal = speed * math.sin(h.get("yaw", 0.0))
    if (h["y"] - door_y) * robot_side > 0.0:
        # Same side as the robot: walking along the corridor past the door is not a conflict
        return crossing or abs(v_normal) >= 0.5 * speed
    # Other side of the door: only people heading through it toward the robot's side
    return v_normal * robot_side >= 0.5 * speed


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
        if finished == bb.urgent_task_name:
            bb.urgent_task_name = None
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

    if bb.active_task_name == bb.urgent_task_name:
        # Keep the urgent state visible (text + cyan ring) for the whole urgent delivery
        bb.hri_message = f"ACIL GOREV YURUTULUYOR -> Hedef: {bb.active_task_name} ({dist:.1f}m)"
    else:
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
