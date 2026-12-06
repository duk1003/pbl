"""Simulate finite lane queues and fixed signal cycles on a rectangular grid."""

from __future__ import annotations

import argparse
import json
from abc import ABC, abstractmethod
from bisect import bisect_right
from collections import defaultdict, deque
from dataclasses import dataclass, field
from decimal import Decimal
from enum import IntEnum
from fractions import Fraction
from itertools import accumulate
from pathlib import Path
from random import Random


class LaneProgressDirection(IntEnum):
    LEFT = 0
    STRAIGHT = 1
    RIGHT = 2


class Direction2D(IntEnum):
    RIGHT = 0
    UP = 1
    LEFT = 2
    DOWN = 3

    @property
    def opposite(self):
        return Direction2D((self + 2) % 4)


Point = tuple[int, int]
OFFSETS = ((0, 1), (-1, 0), (0, -1), (1, 0))
SIDES = ("E", "N", "W", "S")
POLICIES = ("fifo", "greedy", "round_robin")
PHASES = (
    ((Direction2D.UP, Direction2D.DOWN), LaneProgressDirection.STRAIGHT),
    ((Direction2D.RIGHT, Direction2D.LEFT), LaneProgressDirection.STRAIGHT),
    ((Direction2D.UP, Direction2D.DOWN), LaneProgressDirection.LEFT),
    ((Direction2D.RIGHT, Direction2D.LEFT), LaneProgressDirection.LEFT),
)
PHASE_NAMES = ("남북 직진", "동서 직진", "남북 좌회전", "동서 좌회전")
LANE_KINDS = (("L", (0,)), ("LS", (0, 1)), ("S", (1,)), ("R", (2,)))
RIGHT_TURN_CHECKS = ("exit", "both")
# Seconds per step: one queued car leaves a lane per step, and ~2 s is a saturation headway.
DEFAULT_TIME_STEP = 2


def turn_target(source, movement):
    """Side a vehicle leaves through after entering from ``source``."""
    return Direction2D((source + 3 - movement) % 4)


def seconds(value):
    return f"{float(value):g}"


@dataclass(frozen=True)
class Pattern:
    allowed: tuple[tuple[bool, ...], ...]

    def allows(self, direction, movement):
        return self.allowed[direction][movement]


@dataclass(frozen=True)
class PedestrianRule:
    """Crosswalk signals derived from the vehicle pattern.

    The crosswalk on a leg gets a walk signal when no signal-controlled
    (left or through) movement enters from or exits into that leg. The walk
    signal lasts ``walk_time`` from the start of the phase; a right turn whose
    exit crosswalk (and, with ``check_entry``, its entry crosswalk) is in its
    walk interval must wait.
    """
    walk_time: Fraction
    check_entry: bool = False

    def crosswalks(self, pattern):
        busy = [False] * 4
        for source in Direction2D:
            for movement in (LaneProgressDirection.LEFT, LaneProgressDirection.STRAIGHT):
                if pattern.allows(source, movement):
                    busy[source] = busy[turn_target(source, movement)] = True
        return tuple(not leg for leg in busy)

    def walk_signals(self, pattern, elapsed):
        if elapsed >= self.walk_time:
            return (False,) * 4
        return self.crosswalks(pattern)

    def blocks(self, walk, source, movement):
        if movement != LaneProgressDirection.RIGHT:
            return False
        return walk[turn_target(source, movement)] or (self.check_entry and walk[source])

    def blocks_whole_phase(self, pattern, duration, source, movement):
        return duration <= self.walk_time and self.blocks(self.crosswalks(pattern), source, movement)


def four_phase_patterns(free_right=False):
    return tuple(Pattern(tuple(tuple((direction in sources and movement == allowed)
                                     or (free_right and movement == LaneProgressDirection.RIGHT)
                                     for movement in LaneProgressDirection)
                               for direction in Direction2D))
                 for sources, allowed in PHASES)


@dataclass(eq=False)
class Lane:
    vehicle_capacity: Fraction | None
    vehicles: deque[Vehicle] = field(default_factory=deque)
    movements: tuple[int, ...] = ()

    def is_full(self, reserved=0):
        return (self.vehicle_capacity is not None
                and len(self.vehicles) + reserved >= self.vehicle_capacity)


@dataclass(eq=False)
class Edge(ABC):
    id: str
    tail: Point | None
    head: Point | None
    direction: Direction2D
    lanes: tuple[Lane, ...]

    def eligible_lanes(self, movement):
        return (lane for lane in self.lanes if movement in lane.movements)

    def pick_lane(self, movement, reservations):
        choices = [(len(lane.vehicles) + reservations.get(lane, 0), len(lane.movements), lane)
                   for lane in self.eligible_lanes(movement) if not lane.is_full(reservations.get(lane, 0))]
        return min(choices, default=(0, 0, None), key=lambda item: item[:2])[2]

    @abstractmethod
    def may_put(self, vehicle, reserved=0):
        raise NotImplementedError

    @abstractmethod
    def put(self, vehicle, now, tick, lane=None):
        raise NotImplementedError


class InfiniteEdge(Edge):
    def spawn(self, vehicle, now, tick):
        if self is not vehicle.start or vehicle.progression != 0 or vehicle.entered_at is not None:
            raise RuntimeError(f"Invalid spawn edge for {vehicle.id}")
        vehicle.entered_at = now
        vehicle.queued_since = tick
        self.pick_lane(vehicle.route[0].movement, {}).vehicles.append(vehicle)

    def may_put(self, vehicle, reserved=0):
        return self is vehicle.destination

    def put(self, vehicle, now, tick, lane=None):
        if self is not vehicle.destination:
            raise RuntimeError(f"Invalid destination edge for {vehicle.id}")
        vehicle.advance_to(self, tick)
        vehicle.arrive(now)


class FiniteEdge(Edge):
    def receiving_lane(self, vehicle, reservations=None):
        # The next lane is chosen for the turn at this edge's head.
        return self.pick_lane(vehicle.route[vehicle.progression + 1].movement, reservations or {})

    def may_put(self, vehicle, reservations=None):
        return self.receiving_lane(vehicle, reservations) is not None

    def put(self, vehicle, now, tick, lane=None):
        if lane is None:
            lane = self.receiving_lane(vehicle)
        if lane is None or lane.is_full():
            raise RuntimeError(f"Receiving lane on {self.id} is full")
        vehicle.advance_to(self, tick)
        lane.vehicles.append(vehicle)


@dataclass(frozen=True)
class VehicleInput:
    id: str
    start: InfiniteEdge
    destination: InfiniteEdge
    path: tuple[FiniteEdge, ...]
    spawn_time: Fraction


@dataclass(frozen=True)
class Segment:
    intersection: Point
    source: Direction2D
    movement: LaneProgressDirection
    target: Direction2D


@dataclass
class Vehicle:
    id: str
    start: InfiniteEdge
    destination: InfiniteEdge
    path: tuple[FiniteEdge, ...]
    route: tuple[Segment, ...]
    input_order: int
    progression: int = 0
    queued_since: int = 0
    entered_at: Fraction | None = None
    arrived_at: Fraction | None = None

    @property
    def has_arrived(self):
        return self.arrived_at is not None

    @property
    def next_edge(self):
        if self.progression < len(self.path):
            return self.path[self.progression]
        return self.destination

    def advance_to(self, edge, tick):
        if self.progression > len(self.path) or edge is not self.next_edge:
            raise RuntimeError(f"Invalid route transition for {self.id}")
        self.progression += 1
        self.queued_since = tick

    def arrive(self, now):
        if self.progression != len(self.path) + 1:
            raise RuntimeError(f"{self.id} arrived before finishing its route")
        if not self.has_arrived:
            self.arrived_at = now


@dataclass
class Intersection:
    point: Point
    patterns: tuple[Pattern, ...]
    pattern_durations: tuple[Fraction, ...]
    inward_edges: tuple[Edge, ...]
    outward_edges: tuple[Edge, ...]
    _phase_ends: tuple[Fraction, ...] = field(init=False, repr=False)

    def __post_init__(self):
        self._phase_ends = tuple(accumulate(self.pattern_durations))

    def phase_at(self, now):
        return self.phase_elapsed(now)[0]

    def phase_elapsed(self, now):
        offset = now % self._phase_ends[-1]
        phase = bisect_right(self._phase_ends, offset)
        return phase, offset - (self._phase_ends[phase - 1] if phase else 0)


class DirectionControl:
    def __init__(self, settings):
        self.policy = settings["policy"]
        if self.policy not in POLICIES:
            raise ValueError("신호 알고리즘 또는 패턴을 확인하세요.")
        self.durations = settings.get("durations", [settings.get("first", 1)] * 2
                                      + [settings.get("second", 1)] * 2)
        if (not isinstance(self.durations, (list, tuple)) or len(self.durations) != 4
                or any(type(duration) is not int or duration < 1 for duration in self.durations)
                or sum(self.durations) > 100):
            raise ValueError("네 현시의 길이는 양의 정수이며 합계는 4~100 step여야 합니다.")
        self.patterns = four_phase_patterns()
        self.active = {}
        self.selections = defaultdict(int)

    def phase_at(self, intersection, tick):
        point = intersection.point
        phase, end, since = self.active.get(point, (None, 0, 0))
        if tick >= end:
            chosen = self.choose(intersection, self.selections[point])
            self.selections[point] += 1
            # Choosing the same phase again extends it; the walk signal does not restart.
            if chosen != phase or tick != end:
                since = tick
            phase = chosen
            self.active[point] = (phase, tick + self.durations[phase], since)
        return phase

    def elapsed(self, intersection, tick):
        """Steps since the current phase started without interruption."""
        return tick - self.active[intersection.point][2]

    def choose(self, intersection, block):
        if self.policy == "round_robin":
            return block % len(self.patterns)
        options = []
        for phase, pattern in enumerate(self.patterns):
            # A blocked head must not keep winning FIFO's age comparison and
            # hold every other approach at red indefinitely.
            queues = [(direction, lane.vehicles)
                      for direction, edge in enumerate(intersection.inward_edges)
                      for lane in edge.lanes if lane.vehicles and pattern.allows(
                          direction, lane.vehicles[0].route[lane.vehicles[0].progression].movement)
                      and lane.vehicles[0].next_edge.may_put(lane.vehicles[0])]
            oldest = min(((q[0].queued_since, q[0].input_order) for _, q in queues),
                         default=(float("inf"), float("inf")))
            score = 0
            if self.policy == "greedy":
                cursors = [0] * len(queues)
                reservations = defaultdict(int)
                for _ in range(self.durations[phase]):
                    for i, (direction, queue) in enumerate(queues):
                        if cursors[i] == len(queue):
                            continue
                        vehicle = queue[cursors[i]]
                        if not pattern.allows(direction, vehicle.route[vehicle.progression].movement):
                            continue
                        target = vehicle.next_edge
                        if isinstance(target, FiniteEdge):
                            lane = target.receiving_lane(vehicle, reservations)
                            if lane is None:
                                continue
                            reservations[lane] += 1
                        cursors[i] += 1
                        score += 1
            options.append((-score, oldest, phase))
        return min(options)[2]


def segments_for(start, path, destination):
    route = []
    edges = (start, *path, destination)
    for incoming, outgoing in zip(edges, edges[1:]):
        if incoming.head != outgoing.tail:
            raise ValueError(f"Disconnected edges {incoming.id} and {outgoing.id}")
        source = incoming.direction.opposite
        turn = (source + 3 - outgoing.direction) % 4
        if turn == 3:
            raise ValueError(f"U-turn from {incoming.id} to {outgoing.id} is unsupported")
        movement = LaneProgressDirection(turn)
        if not any(movement in lane.movements for lane in incoming.lanes):
            raise ValueError(f"No lane for {movement.name} on {incoming.id}")
        route.append(Segment(incoming.head, source, movement, outgoing.direction))
    return tuple(route)


@dataclass(frozen=True)
class Crossing:
    source_lane: Lane
    target_edge: Edge
    vehicle: Vehicle


class Simulator:
    def __init__(self, intersections, inputs, time_step, control, pedestrian=None):
        self.intersections = intersections
        self.time_step = time_step
        self.control = control
        self.pedestrian = pedestrian
        self.tick = 0
        self.deadlocked = False
        self._stationary_checked = False
        self.arrivals = []
        self.total = len(inputs)
        waiting = []
        for order, item in enumerate(inputs):
            try:
                route = segments_for(item.start, item.path, item.destination)
            except ValueError as error:
                raise ValueError(f"Vehicle {item.id}: {error}") from error
            vehicle = Vehicle(item.id, item.start, item.destination, item.path, route, order)
            waiting.append((item.spawn_time, vehicle))
        self.pending = deque(sorted(waiting, key=lambda entry: entry[0]))

    @property
    def complete(self):
        return len(self.arrivals) == self.total

    def no_possible_crossing(self):
        """Prove a stationary queue state cannot move under any signal phase.

        No graph search or future simulation is needed: without a first legal
        crossing, no receiving space or queue head can ever change. Future
        spawns are handled by the caller, so an empty interval is not a jam.
        """
        waiting = False
        for intersection in self.intersections:
            for direction, edge in enumerate(intersection.inward_edges):
                for lane in edge.lanes:
                    if not lane.vehicles:
                        continue
                    waiting = True
                    vehicle = lane.vehicles[0]
                    movement = vehicle.route[vehicle.progression].movement
                    if self.may_ever_cross(intersection, direction, movement):
                        if vehicle.next_edge.may_put(vehicle):
                            return False
        return waiting

    def signal_plan(self, intersection):
        """Patterns and their durations in time units."""
        if self.control:
            return self.control.patterns, tuple(duration * self.time_step for duration in self.control.durations)
        return intersection.patterns, intersection.pattern_durations

    def may_ever_cross(self, intersection, direction, movement):
        free_right = self.control and movement == LaneProgressDirection.RIGHT
        for pattern, duration in zip(*self.signal_plan(intersection)):
            if not free_right and not pattern.allows(direction, movement):
                continue
            if self.pedestrian and self.pedestrian.blocks_whole_phase(pattern, duration, direction, movement):
                continue
            return True
        return False

    def step(self):
        now = self.tick * self.time_step
        spawned = []
        while self.pending and self.pending[0][0] <= now:
            _, vehicle = self.pending.popleft()
            vehicle.start.spawn(vehicle, now, self.tick)
            spawned.append(vehicle.id)

        candidates, right_turns = [], []
        phases, crosswalks, pedestrian_stops = {}, {}, []
        for intersection in self.intersections:
            if self.control:
                phase = self.control.phase_at(intersection, self.tick)
                elapsed = self.control.elapsed(intersection, self.tick) * self.time_step
            else:
                phase, elapsed = intersection.phase_elapsed(now)
            phases[point_id(intersection.point)] = phase
            pattern = (self.control.patterns if self.control else intersection.patterns)[phase]
            walk = None
            if self.pedestrian:
                walk = self.pedestrian.walk_signals(pattern, elapsed)
                crosswalks[point_id(intersection.point)] = list(walk)
            for direction in Direction2D:
                incoming = intersection.inward_edges[direction]
                for lane in incoming.lanes:
                    if not lane.vehicles:
                        continue
                    vehicle = lane.vehicles[0]
                    segment = vehicle.route[vehicle.progression]
                    movement = segment.movement
                    free_right = self.control and movement == LaneProgressDirection.RIGHT
                    if not free_right and not pattern.allows(direction, movement):
                        continue
                    target = intersection.outward_edges[segment.target]
                    position = (intersection.point, direction, movement)
                    if (target is not vehicle.next_edge
                            or (segment.intersection, segment.source, segment.movement) != position
                            or movement not in lane.movements):
                        raise RuntimeError(f"Lane and path disagree for {vehicle.id}")
                    if walk and self.pedestrian.blocks(walk, direction, movement):
                        pedestrian_stops.append((vehicle.id, target.id))
                        continue
                    (right_turns if free_right else candidates).append(Crossing(lane, target, vehicle))

        # Reserve destination space against the start-of-slice queues.
        # A vehicle entering an edge becomes a candidate on the following slice.
        reservations = defaultdict(int)
        accepted, blocked, yielded = [], [], []
        occupied_exits = set()
        for group, must_yield in ((candidates, False), (right_turns, True)):
            group.sort(key=lambda move: (move.vehicle.queued_since, move.vehicle.input_order))
            for move in group:
                target, vehicle = move.target_edge, move.vehicle
                if must_yield and target in occupied_exits:
                    yielded.append((vehicle.id, target.id))
                    continue
                lane = target.receiving_lane(vehicle, reservations) if isinstance(target, FiniteEdge) else None
                if isinstance(target, FiniteEdge) and lane is None:
                    blocked.append((vehicle.id, target.id))
                    continue
                accepted.append((move, lane))
                if lane is not None:
                    reservations[lane] += 1
                if not must_yield:
                    occupied_exits.add(target)

        for move, _ in accepted:
            move.source_lane.vehicles.popleft()
        moved = []
        arrived = []
        for move, lane in accepted:
            vehicle = move.vehicle
            move.target_edge.put(vehicle, now, self.tick, lane)
            moved.append((vehicle.id, move.target_edge.id))
            if vehicle.has_arrived:
                self.arrivals.append(vehicle)
                arrived.append(vehicle.id)
        self.tick += 1
        if moved or spawned:
            self._stationary_checked = False
        # Check at most once per unchanged queue state, only after traffic has
        # stopped and all scheduled vehicles have spawned. A red phase alone
        # cannot trigger this: the check considers every configured phase.
        if not moved and not self.pending and not self._stationary_checked:
            self.deadlocked = self.no_possible_crossing()
            self._stationary_checked = True
        event = {"time": float(now), "phases": phases, "spawned": spawned, "moved": moved,
                 "blocked": blocked, "yielded": yielded, "pedestrian_stops": pedestrian_stops,
                 "arrived": arrived, "deadlocked": self.deadlocked}
        if self.pedestrian:
            event["crosswalks"] = crosswalks
        return event

    def run(self, max_steps, on_step=None):
        for _ in range(max_steps):
            if self.complete or self.deadlocked:
                break
            event = self.step()
            if on_step is not None:
                on_step(event)
        durations = [vehicle.arrived_at - vehicle.entered_at + self.time_step for vehicle in self.arrivals]
        return {
            "complete": self.complete,
            "deadlocked": self.deadlocked,
            "deadlock_step": self.tick if self.deadlocked else None,
            "total": self.total,
            "steps": self.tick,
            "last_tick_time": float((self.tick - 1) * self.time_step) if self.tick else None,
            "arrived": len(self.arrivals),
            "in_network": self.total - len(self.pending) - len(self.arrivals),
            "pending": len(self.pending),
            "mean_travel_time": float(sum(durations) / len(durations)) if durations else None,
            "mean_delay": (float(sum(duration - len(vehicle.route) * self.time_step
                                     for duration, vehicle in zip(durations, self.arrivals)) / len(durations))
                           if durations else None),
            "arrival_times": {vehicle.id: float(vehicle.arrived_at) for vehicle in self.arrivals},
        }


def point_id(point):
    return f"{point[0]},{point[1]}"


def as_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float, Decimal)):
        raise ValueError(f"{label} must be a finite number")
    try:
        return Fraction(str(value))
    except ValueError as error:
        raise ValueError(f"{label} must be a finite number") from error


def capacities(values, label):
    if not isinstance(values, list) or len(values) not in (3, 4):
        raise ValueError(f"{label} must contain left/straight/right capacities and optionally a shared capacity")
    counts = tuple(as_number(value, label) for value in values)
    if any(count < 0 for count in counts):
        raise ValueError(f"{label} capacities must be nonnegative")
    return counts


def cycle(settings):
    raw_patterns = settings["patterns"]
    raw_durations = settings["durations"]
    if (not isinstance(raw_patterns, list) or not raw_patterns or not isinstance(raw_durations, list)
            or len(raw_patterns) != len(raw_durations)):
        raise ValueError("patterns and durations must have the same nonzero length")
    patterns = []
    for matrix in raw_patterns:
        if (not isinstance(matrix, list) or len(matrix) != 4
                or any(not isinstance(row, list) or len(row) != 3
                       or any(type(flag) is not bool for flag in row) for row in matrix)):
            raise ValueError("Each pattern must be a 4x3 matrix of booleans")
        patterns.append(Pattern(tuple(map(tuple, matrix))))
    durations = tuple(as_number(value, "duration") for value in raw_durations)
    if any(duration <= 0 for duration in durations):
        raise ValueError("Signal durations must be positive")
    return tuple(patterns), durations


def pedestrian_rule(settings):
    """Parse ``pedestrian``; walk time = entry time + crosswalk length / walking speed (seconds)."""
    if settings is None:
        return None
    if not isinstance(settings, dict):
        raise ValueError("pedestrian은 객체여야 합니다.")
    if settings.get("enabled", True) is False:
        return None
    entry = as_number(settings.get("entry_time", 7), "pedestrian.entry_time")
    length = as_number(settings.get("crosswalk_length", 20), "pedestrian.crosswalk_length")
    speed = as_number(settings.get("walk_speed", 1), "pedestrian.walk_speed")
    check = settings.get("right_turn_check", "exit")
    if entry < 4:
        raise ValueError("보행 진입 시간은 최소 4초입니다.")
    if length <= 0 or speed <= 0:
        raise ValueError("횡단보도 길이와 보행 속도는 양수여야 합니다.")
    if check not in RIGHT_TURN_CHECKS:
        raise ValueError("right_turn_check는 exit 또는 both여야 합니다.")
    return PedestrianRule(entry + length / speed, check == "both")


def check_walk_time(sim):
    """Every phase that shows a walk signal must last at least the walk time."""
    rule = sim.pedestrian
    plans = ([("", sim.control.patterns, sim.signal_plan(None)[1])] if sim.control else
             [(f"교차로 {point_id(i.point)} ", i.patterns, i.pattern_durations) for i in sim.intersections])
    for prefix, patterns, durations in plans:
        for phase, (pattern, duration) in enumerate(zip(patterns, durations)):
            if any(rule.crosswalks(pattern)) and duration < rule.walk_time:
                name = PHASE_NAMES[phase] if sim.control else f"패턴 {phase + 1}"
                raise ValueError(f"보행자 신호가 켜지는 현시는 최소 보행 시간 {seconds(rule.walk_time)}초 "
                                 f"이상이어야 합니다: {prefix}{name} {seconds(duration)}초")


def default_cycle(time_step):
    return four_phase_patterns(free_right=True), (time_step,) * 4


def edge_lanes(counts, lane_counts):
    by_kind = dict(zip(("L", "S", "R", "LS"), counts))
    if "LS" not in by_kind:
        left, straight = by_kind["L"], by_kind["S"]
        by_kind["LS"] = min(left, straight) if left is not None else None
    return tuple(Lane(by_kind[kind], movements=movements)
                 for kind, movements in LANE_KINDS for _ in range(lane_counts[kind]))


def boundary_id(point, direction):
    row, col = point
    side = SIDES[direction]
    return f"{side}{row if direction in (Direction2D.RIGHT, Direction2D.LEFT) else col}"


def layout_points(rows, cols, layout):
    if type(rows) is not int or type(cols) is not int or rows < 1 or cols < 1:
        raise ValueError("행과 열은 양의 정수여야 합니다.")
    if layout is None:
        return [(row, col) for row in range(rows) for col in range(cols)]
    if not isinstance(layout, list) or not layout:
        raise ValueError("교차로를 한 곳 이상 선택하세요.")
    if any(not isinstance(point, list) or len(point) != 2 or type(point[0]) is not int
           or type(point[1]) is not int or not 0 <= point[0] < rows or not 0 <= point[1] < cols
           for point in layout):
        raise ValueError("layout의 교차로 좌표가 격자 범위를 벗어났습니다.")
    points = set(map(tuple, layout))
    if len(points) != len(layout):
        raise ValueError("layout에 같은 교차로가 두 번 들어 있습니다.")
    return sorted(points)


def build_grid(rows, cols, points, lane_counts, default_counts, edge_overrides, default_signals, signal_changes):
    point_set = set(points)
    inward = {point: [None] * 4 for point in points}
    outward = {point: [None] * 4 for point in points}
    finite = {}
    starts = {}
    destinations = {}
    for point in points:
        row, col = point
        for direction, (dr, dc) in zip(Direction2D, OFFSETS):
            neighbor = (row + dr, col + dc)
            if neighbor in point_set:
                key = f"{point_id(point)}->{point_id(neighbor)}"
                counts = edge_overrides.get(key, default_counts)
                edge = FiniteEdge(key, point, neighbor, direction, edge_lanes(counts, lane_counts))
                finite[key] = edge
                inward[neighbor][direction.opposite] = edge
            else:
                interior = 0 <= neighbor[0] < rows and 0 <= neighbor[1] < cols
                key = f"{point_id(point)}:{SIDES[direction]}" if interior else boundary_id(point, direction)
                edge = InfiniteEdge(key + ":out", point, None, direction, ())
                start = InfiniteEdge(key + ":in", None, point, direction.opposite,
                                     edge_lanes((None,) * 4, lane_counts))
                destinations[key] = edge
                starts[key] = start
                inward[point][direction] = start
            outward[point][direction] = edge
    unknown_edges = edge_overrides.keys() - finite.keys()
    if unknown_edges:
        raise ValueError(f"Unknown finite edges: {', '.join(sorted(unknown_edges))}")
    intersections = []
    for point in points:
        patterns, durations = signal_changes.get(point_id(point), default_signals)
        intersections.append(Intersection(point, patterns, durations, tuple(inward[point]), tuple(outward[point])))
    unknown = signal_changes.keys() - {point_id(point) for point in points}
    if unknown:
        raise ValueError(f"Unknown intersections: {', '.join(sorted(unknown))}")
    return intersections, finite, starts, destinations


def load_scenario(data):
    rows, cols = data["rows"], data["cols"]
    points = layout_points(rows, cols, data.get("layout"))
    configured = data.get("lane_counts", {})
    lane_counts = {"L": 1, "S": 1, "R": 1, "LS": 0, **configured}
    if (set(lane_counts) != {"L", "S", "R", "LS"}
            or any(type(n) is not int or n < 0 for n in lane_counts.values()) or not any(lane_counts.values())):
        raise ValueError("차로 수를 0 이상의 정수로 설정하고 하나 이상 남겨 주세요.")
    time_step = as_number(data.get("time_step", DEFAULT_TIME_STEP), "time_step")
    if time_step <= 0:
        raise ValueError("time_step must be positive")
    default_counts = capacities(data.get("lane_capacity", [5, 5, 5]), "lane_capacity")
    edge_overrides = {key: capacities(values, key) for key, values in data.get("edge_capacities", {}).items()}
    default_signals = cycle(data["signals"]) if "signals" in data else default_cycle(time_step)
    signal_changes = {key: cycle(settings) for key, settings in data.get("intersections", {}).items()}
    intersections, finite, starts, destinations = build_grid(
        rows, cols, points, lane_counts, default_counts, edge_overrides, default_signals, signal_changes)

    inputs = []
    ids = set()
    for item in data["vehicles"]:
        vehicle_id = item["id"]
        if not isinstance(vehicle_id, str) or not vehicle_id or vehicle_id in ids:
            raise ValueError(f"Vehicle id must be a unique nonempty string: {vehicle_id!r}")
        ids.add(vehicle_id)
        time = as_number(item["spawn_time"], f"{vehicle_id} spawn_time")
        if time < 0:
            raise ValueError(f"{vehicle_id} spawn_time must be nonnegative")
        raw_path = item["path"]
        if not isinstance(raw_path, list) or any(not isinstance(edge, str) for edge in raw_path):
            raise ValueError(f"{vehicle_id} path must be a list of finite edge IDs")
        try:
            start, destination = starts[item["start"]], destinations[item["destination"]]
            path = tuple(finite[edge] for edge in raw_path)
        except KeyError as error:
            raise ValueError(f"Vehicle {vehicle_id} refers to unknown edge {error.args[0]}") from error
        inputs.append(VehicleInput(vehicle_id, start, destination, path, time))
    control = DirectionControl(data["control"]) if "control" in data else None
    sim = Simulator(intersections, inputs, time_step, control, pedestrian_rule(data.get("pedestrian")))
    if sim.pedestrian:
        check_walk_time(sim)
    return sim


def route_options(intersections, start, rng=None):
    pending = deque([(start, ())])
    visited = {start}
    while pending:
        incoming, path = pending.popleft()
        source = incoming.direction.opposite
        outgoing_edges = list(intersections[incoming.head].outward_edges)
        if rng is not None:
            rng.shuffle(outgoing_edges)
        for outgoing in outgoing_edges:
            turn = (source + 3 - outgoing.direction) % 4
            if turn == 3 or not any(lane.vehicle_capacity != 0 for lane in incoming.eligible_lanes(turn)):
                continue
            if isinstance(outgoing, InfiniteEdge):
                yield outgoing.id[:-4], path
            elif outgoing not in visited:
                visited.add(outgoing)
                pending.append((outgoing, (*path, outgoing.id)))


def simple_route_options(intersections, start, rng=None):
    shortest = {}
    for destination, path in route_options(intersections, start, rng):
        if destination == start.id[:-3]:
            continue
        points = [point_id(start.head), *(edge.split("->")[1] for edge in path)]
        if len(set(points)) == len(points):
            shortest.setdefault(destination, path)
    return list(shortest.items())


def allowed_turns(intersections, incoming):
    source = incoming.direction.opposite
    for outgoing in intersections[incoming.head].outward_edges:
        turn = (source + 3 - outgoing.direction) % 4
        if turn != 3 and any(lane.vehicle_capacity != 0 for lane in incoming.eligible_lanes(turn)):
            yield outgoing


class RouteSampler:
    """All shortest routes from one entrance, sampled at random.

    One breadth-first search records every shortest predecessor of each edge.
    A route to a destination is then drawn by walking predecessors backwards
    with random choices, so each vehicle costs O(route length) instead of a
    whole-map search. Routes are shortest in edge count, never U-turn, and
    must not revisit an intersection.
    """

    TRIES = 20

    def __init__(self, intersections, start):
        self.start = start
        distance = {start: 0}
        self.predecessors = defaultdict(list)
        ends = defaultdict(list)
        pending = deque([start])
        while pending:
            incoming = pending.popleft()
            for outgoing in allowed_turns(intersections, incoming):
                if isinstance(outgoing, InfiniteEdge):
                    ends[outgoing.id[:-4]].append((distance[incoming], incoming))
                elif outgoing not in distance:
                    distance[outgoing] = distance[incoming] + 1
                    self.predecessors[outgoing].append(incoming)
                    pending.append(outgoing)
                elif distance[outgoing] == distance[incoming] + 1:
                    self.predecessors[outgoing].append(incoming)
        self.last_edges = {}
        for destination, reached in ends.items():
            if destination == start.id[:-3]:
                continue
            best = min(length for length, _ in reached)
            self.last_edges[destination] = [edge for length, edge in reached if length == best]
        # Keep only destinations with a simple shortest route; e.g. without left
        # lanes the shortest route may loop around a block and revisit a junction.
        probe = Random(0)
        self.destinations = sorted(destination for destination in self.last_edges
                                   if self.sample(probe, destination) is not None)

    def sample(self, rng, destination):
        """A random simple shortest route to ``destination``, or None."""
        for _ in range(self.TRIES):
            edge = rng.choice(self.last_edges[destination])
            path = []
            while edge is not self.start:
                path.append(edge)
                edge = rng.choice(self.predecessors[edge])
            points = [self.start.head, *(edge.head for edge in path)]
            if len(set(points)) == len(points):
                return tuple(edge.id for edge in reversed(path))
        return None


def demo_vehicles(scenario, progress=None):
    vehicle_count = scenario.get("vehicle_count", 360)
    if type(vehicle_count) is not int or not 1 <= vehicle_count <= 10000:
        raise ValueError("차량 수는 1~10000대 사이의 정수여야 합니다.")
    if progress:
        progress(None, "차량 생성용 맵을 구성하고 있습니다.")
    sim = load_scenario({**scenario, "vehicles": []})
    intersections = {intersection.point: intersection for intersection in sim.intersections}
    starts = [edge for intersection in sim.intersections for edge in intersection.inward_edges
              if isinstance(edge, InfiniteEdge)]
    routes = []
    for entry_index, start in enumerate(starts):
        options = simple_route_options(intersections, start)
        if options:
            sampler = RouteSampler(intersections, start)
            # Destinations reachable only by a longer simple route keep the searched route.
            longer = {destination: path for destination, path in options
                      if destination not in sampler.last_edges or destination not in sampler.destinations}
            routes.append((start, dict(options), sampler, [*sampler.destinations, *sorted(longer)], longer))
        if progress:
            progress(.1 * (entry_index + 1) / len(starts),
                     f"진입 경로 탐색 {entry_index + 1} / {len(starts)}곳")
    if not routes:
        raise ValueError("현재 차로로 가능한 출입 경로가 없습니다.")
    rng = Random()
    vehicles = []
    for index in range(vehicle_count):
        wave, entry = divmod(index, len(routes))
        start, options, sampler, destinations, longer = routes[entry]
        # Pick the destination, then a random shortest route, independently for every vehicle.
        destination = rng.choice(destinations)
        if destination in longer:
            path = longer[destination]
        else:
            path = sampler.sample(rng, destination)
            if path is None:
                # Very unlikely after the probe; use a randomized full search instead.
                destination, path = rng.choice(simple_route_options(intersections, start, rng)
                                               or list(options.items()))
        # Feed every entrance for 30 steps, then let the accumulated queues drain.
        spawn_tick = wave * 30 // ((vehicle_count + len(routes) - 1) // len(routes))
        vehicles.append({"id": f"V{index + 1}", "start": start.id[:-3],
                         "destination": destination, "path": list(path),
                         "spawn_time": float(spawn_tick * sim.time_step)})
        if progress:
            progress(.1 + .9 * (index + 1) / vehicle_count,
                     f"랜덤 경로 생성 {index + 1} / {vehicle_count}대")
    return vehicles


def find_vehicle_path(scenario, start_id, destination_id):
    sim = load_scenario({**scenario, "vehicles": []})
    intersections = {intersection.point: intersection for intersection in sim.intersections}
    start = next((edge for intersection in sim.intersections for edge in intersection.inward_edges
                  if isinstance(edge, InfiniteEdge) and edge.id == start_id + ":in"), None)
    if start is None:
        raise ValueError("현재 배치에 출발 지점이 없습니다.")
    for destination, path in route_options(intersections, start):
        if destination == destination_id:
            return list(path)
    raise ValueError("선택한 출발과 도착 지점 사이에 통과 가능한 경로가 없습니다.")


def print_step(event):
    phases = " ".join(f"{point}={phase}" for point, phase in event["phases"].items())
    moved = ", ".join(f"{vehicle}->{edge}" for vehicle, edge in event["moved"])
    blocked = ", ".join(f"{vehicle}->{edge}" for vehicle, edge in event["blocked"])
    print(f"t={event['time']:g} phases=[{phases}] spawned={','.join(event['spawned']) or '-'} "
          f"moved={moved or '-'} blocked={blocked or '-'} arrived={','.join(event['arrived']) or '-'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--max-steps", type=int, default=10000)
    parser.add_argument("--trace", action="store_true", help="show per-slice phases, moves, and arrivals")
    parser.add_argument("--json", action="store_true", help="emit structured summary and optional trace")
    args = parser.parse_args()
    if args.max_steps < 1:
        parser.error("--max-steps must be positive")
    try:
        data = json.loads(args.scenario.read_text(encoding="utf-8-sig"), parse_float=Decimal)
        simulator = load_scenario(data)
        events = []
        on_step = None
        if args.trace:
            on_step = events.append if args.json else print_step
        summary = simulator.run(args.max_steps, on_step)
        if args.json:
            if args.trace:
                summary["trace"] = events
            print(json.dumps(summary, ensure_ascii=False))
        else:
            status = ("Complete" if summary["complete"] else
                      "Road blocked" if summary["deadlocked"] else "Step limit reached")
            print(f"{status}: {summary['arrived']}/{summary['total']} arrived in {summary['steps']} slices "
                  f"({summary['in_network']} queued, {summary['pending']} not spawned)")
            if summary["mean_travel_time"] is not None:
                print(f"Mean travel time: {summary['mean_travel_time']:g}")
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        parser.exit(2, f"{error}\n")
    return 0 if summary["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
