"""Simulate finite lane queues and traffic signals on a road network."""

from __future__ import annotations

import argparse
from time import perf_counter_ns
import json
from abc import ABC, abstractmethod
from bisect import bisect_right
from collections import defaultdict, deque
from dataclasses import dataclass, field, replace
from decimal import Decimal
from enum import IntEnum
from fractions import Fraction
from itertools import accumulate
from math import asin, atan2, ceil, cos, degrees, floor, radians, sin, sqrt
from pathlib import Path

if __package__:
    from .algorithms import ADVANCED_POLICIES
    from .algorithms.fifo import oldest_waiting
    from .algorithms.greedy import projected_crossings, throughput_rate
    from .algorithms.max_pressure import direction_priority, storage_pressure as edge_storage_pressure
    from .algorithms.round_robin import choose_direction
    from .evaluation import Evaluation
    from .clearance import count_all_red, green_index, is_all_red, next_green_tick
    from .headway import DISCHARGE_SECONDS, headway_ticks, next_departure
    from .midblock import approach_ticks, car_count, feeders, settings as midblock_settings, split_shape, widens
    from .pedestrians import PedestrianCrossings
    from .scenario_options import grid_travel_settings, grid_travel_ticks, search_scale
    from .signals import BUCHEON_INPUT_IDS, BucheonControl, POLICY as BUCHEON_POLICY
else:
    from algorithms import ADVANCED_POLICIES
    from algorithms.fifo import oldest_waiting
    from algorithms.greedy import projected_crossings, throughput_rate
    from algorithms.max_pressure import direction_priority, storage_pressure as edge_storage_pressure
    from algorithms.round_robin import choose_direction
    from evaluation import Evaluation
    from clearance import count_all_red, green_index, is_all_red, next_green_tick
    from headway import DISCHARGE_SECONDS, headway_ticks, next_departure
    from midblock import approach_ticks, car_count, feeders, settings as midblock_settings, split_shape, widens
    from pedestrians import PedestrianCrossings
    from scenario_options import grid_travel_settings, grid_travel_ticks, search_scale
    from signals import BUCHEON_INPUT_IDS, BucheonControl, POLICY as BUCHEON_POLICY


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
FIXED_ORDER = (Direction2D.RIGHT, Direction2D.LEFT, Direction2D.DOWN, Direction2D.UP)
MAX_PRESSURE_POLICY = "max_pressure"
DP_POLICIES = ("dp_approx", "dp_exact", "dp_greedy")
POLICIES = ("fifo", "greedy", "round_robin", MAX_PRESSURE_POLICY, *DP_POLICIES)
ALL_POLICIES = (*POLICIES, BUCHEON_POLICY, *ADVANCED_POLICIES)
STAGES = {
    "algorithm_only": ((0, 1),),
    "none": ((0, 1),),
    "combined_only": ((0, 1),),
    "straight_first": ((1,), (0, 1)),
    "combined_first": ((0, 1), (1,)),
    "separate": ((1,), (0,)),
}
LANE_KINDS = (("L", (0,)), ("LS", (0, 1)), ("S", (1,)), ("R", (2,)))


@dataclass(frozen=True)
class Pattern:
    allowed: tuple[tuple[bool, ...], ...]

    def allows(self, direction, movement):
        return self.allowed[direction][movement]


@dataclass(eq=False)
class Lane:
    vehicle_capacity: Fraction | None
    vehicles: deque[Vehicle] = field(default_factory=deque)
    movements: tuple[int, ...] = ()
    headway: Fraction | int = 1
    free_at: Fraction | int = 0
    feeds: tuple[Lane, ...] = ()  # approach lanes a through lane opens into at a fork

    def depart(self, tick):
        self.free_at = next_departure(self.free_at, tick, self.headway)
        return self.vehicles.popleft()

    def cars_ahead(self, movement):
        """The line a car joins here, including the approach lane this one opens into."""
        beyond = (len(lane.vehicles) for lane in self.feeds if movement in lane.movements)
        return len(self.vehicles) + min(beyond, default=0)

    def is_full(self, reserved=0):
        return (self.vehicle_capacity is not None
                and len(self.vehicles) + reserved >= self.vehicle_capacity)


@dataclass(eq=False)
class Edge(ABC):
    id: str
    tail: Point | str | None
    head: Point | str | None
    direction: Direction2D | None
    lanes: tuple[Lane, ...]
    tail_slot: int | None = field(default=None, kw_only=True)
    head_slot: int | None = field(default=None, kw_only=True)
    shape: tuple = field(default=(), kw_only=True)
    travel_ticks: int = field(default=0, kw_only=True)
    travel_seconds: tuple[float, ...] = field(default=(), kw_only=True)
    # Two parts of one road that widens: the through lanes and the approach after their fork.
    approach: Edge | None = field(default=None, kw_only=True)
    through: Edge | None = field(default=None, kw_only=True)
    road_shape: tuple = field(default=(), kw_only=True)
    joined: Edge | None = field(default=None, kw_only=True)
    entry_storage: int | None = field(default=None, kw_only=True)  # cars that fit before the stop line of an entry

    @property
    def whole_road(self):
        """The road with the lanes of both its parts, for measures taken from junction to junction."""
        return self.joined or self

    def eligible_lanes(self, movement):
        return (lane for lane in self.lanes if movement in lane.movements)

    def pick_lane(self, movement, reservations, source=None):
        choices = [(lane.cars_ahead(movement) + reservations.get(lane, 0), len(lane.movements), lane)
                   for lane in self.eligible_lanes(movement) if not lane.is_full(reservations.get(lane, 0))
                   and (source is None or not source.feeds or lane in source.feeds)]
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
        vehicle.queued_since = tick + self.travel_ticks
        self.pick_lane(vehicle.route[0].movement, {}).vehicles.append(vehicle)

    def may_put(self, vehicle, reserved=0):
        return self is vehicle.destination

    def put(self, vehicle, now, tick, lane=None):
        if self is not vehicle.destination:
            raise RuntimeError(f"Invalid destination edge for {vehicle.id}")
        vehicle.advance_to(self, tick)
        if not self.travel_ticks:
            vehicle.arrive(now)


@dataclass(eq=False)
class RoadCapacity:
    limit: int
    lanes: list[Lane] = field(default_factory=list)

    def is_full(self, reserved=0):
        return sum(len(lane.vehicles) for lane in self.lanes) + reserved >= self.limit


@dataclass(eq=False)
class FiniteEdge(Edge):
    road_capacity: RoadCapacity | None = None

    def receiving_lane(self, vehicle, reservations=None, source=None):
        # The next lane is chosen for the turn at this edge's head.
        reservations = reservations or {}
        capacity = self.road_capacity
        if capacity is not None and capacity.is_full(reservations.get(capacity, 0)):
            return None
        return self.pick_lane(vehicle.route[vehicle.progression + 1].movement, reservations, source)

    def reserve_lane(self, vehicle, reservations, source=None):
        lane = self.receiving_lane(vehicle, reservations, source)
        if lane is not None:
            reservations[lane] += 1
            if self.road_capacity is not None:
                reservations[self.road_capacity] += 1
        return lane

    def may_put(self, vehicle, reservations=None):
        return self.receiving_lane(vehicle, reservations) is not None

    def put(self, vehicle, now, tick, lane=None):
        if lane is None:
            lane = self.receiving_lane(vehicle)
        if lane is None or lane.is_full():
            raise RuntimeError(f"Receiving lane on {self.id} is full")
        if self.road_capacity is not None and self.road_capacity.is_full():
            raise RuntimeError(f"Road containing {self.id} is full")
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
    intersection: Point | str
    source: int
    movement: LaneProgressDirection
    target: int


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
    fork_waits: dict[int, int] = field(default_factory=dict)  # progression on an approach -> ticks held at its fork

    @property
    def waiting_since(self):
        """When the car would have reached the stop line had its fork not held it."""
        return self.queued_since - self.fork_waits.get(self.progression, 0)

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
        if edge.through is not None:
            self.fork_waits[self.progression] = tick - self.queued_since
        self.queued_since = tick + edge.travel_ticks

    @property
    def free_travel_ticks(self):
        return sum(edge.travel_ticks for edge in (self.start, *self.path, self.destination))

    @property
    def grid_free_travel_ticks(self):
        return len(self.route) + sum(max(0, edge.travel_ticks - 1) for edge in self.path)

    def arrive(self, now):
        if self.progression != len(self.path) + 1:
            raise RuntimeError(f"{self.id} arrived before finishing its route")
        if not self.has_arrived:
            self.arrived_at = now


@dataclass
class Intersection:
    point: Point | str
    patterns: tuple[Pattern, ...]
    pattern_durations: tuple[Fraction, ...]
    inward_edges: tuple[Edge | None, ...]
    outward_edges: tuple[Edge | None, ...]
    signalized: bool = True
    fork_of: tuple | None = None  # (junction, arm) whose approach widens here
    _phase_ends: tuple[Fraction, ...] = field(init=False, repr=False)

    def __post_init__(self):
        self._phase_ends = tuple(accumulate(self.pattern_durations))

    def phase_at(self, now):
        return bisect_right(self._phase_ends, now % self._phase_ends[-1])


class DirectionControl:
    search_scale = 1

    def __init__(self, settings, time_step=Fraction(1), *, geographic=False):
        self.policy = settings["policy"]
        # Old files used the presence of a deadline to select the mode.
        if self.policy == "dp":
            self.policy = "dp_exact" if settings.get("dp_deadline") is not None else "dp_approx"
        self.deadline = settings.get("dp_deadline") if self.policy == "dp_exact" else None
        if self.policy in DP_POLICIES and self.deadline is not None:
            if type(self.deadline) is not int or self.deadline < 1:
                raise ValueError("dp_deadline은 양의 정수여야 합니다.")
        pattern = settings.get("pattern", "straight_first")
        stages = STAGES.get(pattern)
        if self.policy not in POLICIES or stages is None:
            raise ValueError("신호 알고리즘 또는 패턴을 확인하세요.")
        self.starvation_steps = settings.get("starvation_steps")
        if (self.policy == MAX_PRESSURE_POLICY and self.starvation_steps is not None
                and (type(self.starvation_steps) is not int or self.starvation_steps < 1)):
            raise ValueError("장기 대기 우선 기준은 양의 정수 단계로 입력하세요.")
        if pattern == "algorithm_only":
            self.block = (0,)
        elif geographic:
            def ticks(key, default):
                seconds = as_number(settings.get(key, default), key)
                if seconds <= 0 or seconds > 300:
                    raise ValueError(f"{key} must be a valid duration up to 300 seconds")
                return ceil(seconds / time_step)

            if self.policy == MAX_PRESSURE_POLICY and "starvation_seconds" in settings:
                self.starvation_steps = ticks("starvation_seconds", self.starvation_steps)
            controls = (("green_seconds", 12),) if pattern == "none" else (
                ("first_seconds", settings.get("first", 10)), ("second_seconds", settings.get("second", 6)))
            durations = tuple(ticks(key, default) for key, default in controls[:len(stages)])
            self.block = tuple(index for index, duration in enumerate(durations) for _ in range(duration))
        elif pattern == "none":
            self.block = (0,)
        else:
            durations = tuple(settings.get(key, 1) for key in ("first", "second")[:len(stages)])
            if any(type(duration) is not int or not 1 <= duration <= 60 for duration in durations):
                raise ValueError("신호 구간 길이는 1~60단계의 정수여야 합니다.")
            self.block = tuple(index for index, duration in enumerate(durations) for _ in range(duration))
        self.phase_count = len(stages)
        self.stages = stages
        self.patterns_by_size = {}
        self.patterns = self.patterns_for(4)
        self.directions = {}

    def patterns_at(self, intersection):
        return self.patterns_for(len(intersection.inward_edges))

    def patterns_for(self, size):
        if size not in self.patterns_by_size:
            self.patterns_by_size[size] = tuple(
                Pattern(tuple(tuple(direction == source and movement in allowed
                                    for movement in LaneProgressDirection) for direction in range(size)))
                for source in range(size) for allowed in self.stages)
        return self.patterns_by_size[size]

    def phase_at(self, intersection, tick, choices=None):
        block, offset = divmod(green_index(tick), len(self.block))
        if offset == 0:
            self.directions[intersection.point] = (choices[intersection.point] if choices is not None
                                                  else self.choose(intersection, block, tick))
        return self.directions[intersection.point] * self.phase_count + self.block[offset]

    def choose(self, intersection, block, tick=None):
        if self.policy == "round_robin":
            return choose_direction(intersection, block, FIXED_ORDER)
        tick = next_green_tick(0, block * len(self.block)) if tick is None else tick
        options = self.direction_priorities(intersection, tick)
        return min(options)[-1] if options else 0

    def direction_priorities(self, intersection, tick):
        options = []
        for direction, edge in enumerate(intersection.inward_edges):
            if edge is None:
                continue
            lanes = [lane for lane in edge.lanes if lane.vehicles
                     and lane.vehicles[0].route[lane.vehicles[0].progression].movement != LaneProgressDirection.RIGHT]
            oldest = oldest_waiting([lane.vehicles for lane in lanes], tick)
            if self.policy == MAX_PRESSURE_POLICY:
                options.append(self.max_pressure_priority(intersection, direction, lanes, tick, oldest))
            else:
                rate = 0
                if self.policy in ("greedy", "dp_greedy"):
                    count = sum(1 for _ in self.projected_crossings(intersection, direction, lanes, tick))
                    rate = throughput_rate(count, next_green_tick(tick, len(self.block)) - tick)
                options.append((-rate, oldest, direction))
        return options

    def projected_crossings(self, intersection, direction, lanes, tick):
        return projected_crossings(self, intersection, direction, lanes, tick, FiniteEdge)

    def max_pressure_priority(self, intersection, direction, lanes, tick, oldest_waiting):
        return direction_priority(self, intersection, direction, lanes, tick, InfiniteEdge, oldest_waiting)


def storage_pressure(edge):
    return edge_storage_pressure(edge, InfiniteEdge)



def movement_between(incoming, outgoing):
    if incoming.head_slot is None:
        source = incoming.direction.opposite
        turn = (source + 3 - outgoing.direction) % 4
        return source, (None if turn == 3 else LaneProgressDirection(turn)), outgoing.direction
    source, target = incoming.head_slot, outgoing.tail_slot
    if source == target:
        return source, None, target
    prev_lat, prev_lon = incoming.shape[-2]
    lat, lon = incoming.shape[-1]
    next_lat, next_lon = outgoing.shape[1]
    scale = cos(radians(lat))
    ax, ay = (lon - prev_lon) * scale, lat - prev_lat
    bx, by = (next_lon - lon) * scale, next_lat - lat
    angle = degrees(atan2(ax * by - ay * bx, ax * bx + ay * by))
    movement = LaneProgressDirection.LEFT if angle > 35 else (
        LaneProgressDirection.RIGHT if angle < -35 else LaneProgressDirection.STRAIGHT)
    return source, movement, target


def segments_for(start, path, destination):
    route = []
    edges = (start, *path, destination)
    for incoming, outgoing in reversed(tuple(zip(edges, edges[1:]))):
        if incoming.approach is not None:
            # A through lane is chosen for the turn at the junction beyond its fork.
            route.append(Segment(incoming.head, incoming.head_slot, route[-1].movement, outgoing.tail_slot))
            continue
        if incoming.head != outgoing.tail:
            raise ValueError(f"Disconnected edges {incoming.id} and {outgoing.id}")
        source, movement, target = movement_between(incoming, outgoing)
        if movement is None:
            raise ValueError(f"U-turn from {incoming.id} to {outgoing.id} is unsupported")
        if not any(movement in lane.movements for lane in incoming.lanes):
            raise ValueError(f"No lane for {movement.name} on {incoming.id}")
        route.append(Segment(incoming.head, source, movement, target))
    return tuple(reversed(route))


@dataclass(frozen=True)
class Crossing:
    source_lane: Lane
    target_edge: Edge
    vehicle: Vehicle
    unsignalized: bool = False


class Simulator:
    def __init__(self, intersections, inputs, time_step, control, *, geographic=False, pedestrians=False):
        self.intersections = intersections
        self.time_step = time_step
        self.control = control
        self.geographic = geographic
        self.pedestrians = PedestrianCrossings(intersections, time_step, pedestrians)
        self.tick = 0
        self.arrivals = []
        self.exiting = []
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

        self.signal_ns = 0
        self.planner = None
        if control and control.policy in DP_POLICIES:
            if __package__:
                from .network_dp import NetworkDP
            else:
                from network_dp import NetworkDP
            self.planner = NetworkDP(self, control.deadline)

    @property
    def complete(self):
        return len(self.arrivals) == self.total

    def release_vehicles(self):
        now = self.tick * self.time_step
        spawned = []
        while self.pending and self.pending[0][0] <= now:
            _, vehicle = self.pending.popleft()
            vehicle.start.spawn(vehicle, now, self.tick)
            spawned.append(vehicle.id)

        return spawned

    def step(self, choices=None):
        if self.planner is not None and choices is None:
            started = perf_counter_ns()
            choices = self.planner.choose()
            self.signal_ns += perf_counter_ns() - started
        now = self.tick * self.time_step
        arrived = []
        for vehicle in self.exiting:
            if vehicle.queued_since <= self.tick:
                vehicle.arrive(now)
                self.arrivals.append(vehicle)
                arrived.append(vehicle.id)
        self.exiting[:] = [vehicle for vehicle in self.exiting if not vehicle.has_arrived]
        spawned = self.release_vehicles()
        forced_all_red = is_all_red(self.tick)
        candidates, right_turns, pedestrian_yields = [], [], []
        crosswalks = self.pedestrians.active(self.tick)
        phases = {}
        for intersection in self.intersections:
            crossing = crosswalks.get(intersection.point)
            pattern = None
            if not intersection.signalized:
                phase = None
            else:
                patterns = self.control.patterns_at(intersection) if self.control else intersection.patterns
                if forced_all_red:
                    phases[point_id(intersection.point)] = len(patterns)
                    continue
                if self.control:
                    started = perf_counter_ns() if choices is None else None
                    phase = self.control.phase_at(intersection, self.tick, choices)
                    if started is not None:
                        self.signal_ns += perf_counter_ns() - started
                else:
                    phase = intersection.phase_at(green_index(self.tick) * self.time_step)
                pattern = patterns[phase]
            phases[point_id(intersection.point)] = phase
            for direction, incoming in enumerate(intersection.inward_edges):
                if incoming is None:
                    continue
                for lane in incoming.lanes:
                    if not lane.vehicles:
                        continue
                    vehicle = lane.vehicles[0]
                    if lane.free_at > self.tick or vehicle.queued_since > self.tick:
                        continue
                    segment = vehicle.route[vehicle.progression]
                    movement = segment.movement
                    free_right = (intersection.signalized and self.control and movement == LaneProgressDirection.RIGHT
                                  and ((not self.geographic and self.control.policy != BUCHEON_POLICY)
                                       or any(any(row) for row in pattern.allowed)))
                    if pattern is not None and not free_right and not pattern.allows(direction, movement):
                        continue
                    if crossing in (direction, segment.target):
                        pedestrian_yields.append(vehicle.id)
                        continue
                    target = intersection.outward_edges[segment.target]
                    position = (intersection.point, direction, movement)
                    if (target is not vehicle.next_edge
                            or (segment.intersection, segment.source, segment.movement) != position
                            or movement not in lane.movements):
                        raise RuntimeError(f"Lane and path disagree for {vehicle.id}")
                    (right_turns if free_right else candidates).append(
                        Crossing(lane, target, vehicle, unsignalized=not intersection.signalized and intersection.fork_of is None))

        # Reserve destination space against the start-of-slice queues.
        # A vehicle entering an edge becomes a candidate on the following slice.
        reservations = defaultdict(int)
        accepted, blocked, yielded = [], [], []
        occupied_exits = set()
        occupied_unsignalized = set()
        for group, must_yield in ((candidates, False), (right_turns, True)):
            group.sort(key=lambda move: (move.vehicle.waiting_since, move.vehicle.input_order))
            for move in group:
                target, vehicle = move.target_edge, move.vehicle
                if (must_yield and target in occupied_exits) or (move.unsignalized and target.tail in occupied_unsignalized):
                    yielded.append((vehicle.id, target.id))
                    continue
                lane = target.reserve_lane(vehicle, reservations, move.source_lane) if isinstance(target, FiniteEdge) else None
                if isinstance(target, FiniteEdge) and lane is None:
                    blocked.append((vehicle.id, target.id))
                    continue
                accepted.append((move, lane))
                if move.unsignalized:
                    occupied_unsignalized.add(target.tail)
                if not must_yield:
                    occupied_exits.add(target)

        for move, _ in accepted:
            move.source_lane.depart(self.tick)
        moved = []
        for move, lane in accepted:
            vehicle = move.vehicle
            move.target_edge.put(vehicle, now, self.tick, lane)
            moved.append((vehicle.id, move.target_edge.id))
            if vehicle.has_arrived:
                self.arrivals.append(vehicle)
                arrived.append(vehicle.id)
            elif move.target_edge is vehicle.destination:
                self.exiting.append(vehicle)
        self.tick += 1
        return {"time": float(now), "phases": phases, "spawned": spawned, "moved": moved,
                "forced_all_red": forced_all_red,
                "blocked": blocked, "yielded": yielded, "arrived": arrived,
                **({"pedestrian_crossings": [(point_id(point), arm) for point, arm in crosswalks.items()],
                    "pedestrian_yields": pedestrian_yields} if self.pedestrians.enabled else {})}

    def run(self, max_steps, on_step=None, *, evaluate=False):
        start_tick = self.tick
        if self.planner and self.control.policy == "dp_exact" and not self.planner.plan:
            limit = self.tick + max_steps
            self.planner.deadline = min(self.control.deadline or limit, limit)
        self.signal_ns = 0
        evaluation = Evaluation(self, max_steps) if evaluate and self.tick == 0 else None
        measures = evaluation.initial() if evaluation else None
        for _ in range(max_steps):
            if self.complete:
                break
            event = self.step()
            if evaluation:
                measures = evaluation.record(measures, event, self.tick - 1)
            if on_step is not None:
                on_step(event)
        durations = [vehicle.arrived_at - vehicle.entered_at + (0 if self.geographic else self.time_step)
                     for vehicle in self.arrivals]
        summary = {
            "complete": self.complete,
            "signal_ms": self.signal_ns / 1_000_000,
            "total": self.total,
            "steps": self.tick,
            "forced_all_red_steps": count_all_red(start_tick, self.tick),
            "scheduled_all_red_steps": count_all_red(start_tick, start_tick + max_steps),
            "last_tick_time": float((self.tick - 1) * self.time_step) if self.tick else None,
            "arrived": len(self.arrivals),
            "in_network": self.total - len(self.pending) - len(self.arrivals),
            "pending": len(self.pending),
            "mean_travel_time": float(sum(durations) / len(durations)) if durations else None,
            "mean_delay": (float(sum(duration - (vehicle.free_travel_ticks if self.geographic else vehicle.grid_free_travel_ticks) * self.time_step
                                     for duration, vehicle in zip(durations, self.arrivals)) / len(durations))
                           if durations else None),
            "arrival_times": {vehicle.id: float(vehicle.arrived_at) for vehicle in self.arrivals},
        }
        if evaluation:
            summary["evaluation"] = evaluation.report(measures)
        return summary


def point_id(point):
    if isinstance(point, str):
        return point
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


def cycle(settings, size=4):
    raw_patterns = settings["patterns"]
    raw_durations = settings["durations"]
    if (not isinstance(raw_patterns, list) or not raw_patterns or not isinstance(raw_durations, list)
            or len(raw_patterns) != len(raw_durations)):
        raise ValueError("patterns and durations must have the same nonzero length")
    patterns = []
    for matrix in raw_patterns:
        if (not isinstance(matrix, list) or len(matrix) != size
                or any(not isinstance(row, list) or len(row) != 3
                       or any(type(flag) is not bool for flag in row) for row in matrix)):
            raise ValueError(f"Each pattern must be a {size}x3 matrix of booleans")
        patterns.append(Pattern(tuple(map(tuple, matrix))))
    durations = tuple(as_number(value, "duration") for value in raw_durations)
    if any(duration <= 0 for duration in durations):
        raise ValueError("Signal durations must be positive")
    return tuple(patterns), durations


def default_cycle(size=4, seconds=1):
    matrices = [Pattern(tuple((direction == source,) * 3 for direction in range(size)))
                for source in range(size)]
    return tuple(matrices), (Fraction(seconds),) * len(matrices)


def edge_lanes(counts, lane_counts, movements=None):
    by_kind = dict(zip(("L", "S", "R", "LS"), counts))
    if "LS" not in by_kind:
        left, straight = by_kind["L"], by_kind["S"]
        by_kind["LS"] = min(left, straight) if left is not None else None
    if movements is not None:
        lanes = []
        for kind in movements:
            capacity = by_kind[kind] if kind in by_kind else min(
                (by_kind[turn] for turn in kind if by_kind[turn] is not None),
                default=None if counts[0] is None else 0)
            lanes.append(Lane(capacity, movements=tuple("LSR".index(turn) for turn in kind)))
        return tuple(lanes)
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


def grid_connections(rows, cols, points):
    point_set = set(points)
    connections = {}
    for point in points:
        row, col = point
        for direction, (dr, dc) in zip(Direction2D, OFFSETS):
            neighbor = (row + dr, col + dc)
            if neighbor in point_set:
                connections[point, direction] = neighbor
            else:
                interior = 0 <= neighbor[0] < rows and 0 <= neighbor[1] < cols
                connections[point, direction] = (
                    f"{point_id(point)}:{SIDES[direction]}" if interior else boundary_id(point, direction))
    return connections


def road_point(values):
    if (not isinstance(values, list) or len(values) != 2
            or any(type(value) is not int or value < 0 for value in values)):
        raise ValueError("교차로 좌표는 0 이상의 정수 두 개로 입력하세요.")
    return tuple(values)


def road_connections(roads, ports, *, auto_ports=True):
    if not isinstance(roads, list) or not isinstance(ports, dict):
        raise ValueError("roads는 도로 배열, ports는 출입구 객체로 입력하세요.")
    connections = {}
    road_capacities = {}
    points = set()
    horizontal, vertical = [], []
    for road in roads:
        if not isinstance(road, list) or len(road) not in (2, 3):
            raise ValueError("도로마다 양쪽 교차로 좌표와 선택 항목인 최대 차량 수를 입력하세요.")
        start, end = sorted(map(road_point, road[:2]))
        row, col = start
        end_row, end_col = end
        if start == end or (row != end_row and col != end_col):
            raise ValueError(f"{point_id(start)} – {point_id(end)} 도로는 가로 또는 세로로 연결하세요.")
        if row == end_row:
            direction = Direction2D.RIGHT
            horizontal.append((row, col, end_col))
        else:
            direction = Direction2D.DOWN
            vertical.append((col, row, end_row))
        if (start, direction) in connections or (end, direction.opposite) in connections:
            raise ValueError(f"{point_id(start)} – {point_id(end)} 도로가 중복되거나 같은 방향을 사용합니다.")
        connections[start, direction] = end
        connections[end, direction.opposite] = start
        if len(road) == 3:
            limit = road[2]
            if type(limit) is not int or not 1 <= limit <= 2**53 - 1:
                raise ValueError(f"{point_id(start)} – {point_id(end)} 도로의 최대 차량 수는 양의 정수여야 합니다.")
            road_capacities[start, end] = RoadCapacity(limit)
        points.update((start, end))

    for name, location in ports.items():
        if (not isinstance(name, str) or not name or any(char.isspace() for char in name)
                or not isinstance(location, list) or len(location) != 3 or location[2] not in SIDES):
            raise ValueError("출입구마다 이름, 교차로 좌표, 방향(E/N/W/S)을 입력하세요.")
        point = road_point(location[:2])
        direction = Direction2D(SIDES.index(location[2]))
        if (point, direction) in connections:
            raise ValueError(f"{name} 출입구 방향에 이미 도로나 출입구가 있습니다.")
        connections[point, direction] = name
        points.add(point)

    if not points:
        raise ValueError("도로 또는 출입구를 한 곳 이상 입력하세요.")
    for spans, axis in ((horizontal, 0), (vertical, 1)):
        positions = defaultdict(list)
        for point in sorted(points, key=lambda point: point[1 - axis]):
            positions[point[axis]].append(point[1 - axis])
        for fixed, start, end in spans:
            values = positions[fixed]
            if values[bisect_right(values, start)] < end:
                raise ValueError("도로가 중간 교차로를 지나갑니다. 교차로에서 도로를 나눠 입력하세요.")
    long_vertical = [(col, top, bottom) for col, top, bottom in vertical if bottom - top > 1]
    for row, left, right in horizontal:
        if right - left > 1 and any(left < col < right and top < row < bottom
                                    for col, top, bottom in long_vertical):
            raise ValueError("도로가 교차하는 지점에서 각 도로를 나눠 입력하세요.")
    points = sorted(points)
    for point in points if auto_ports else ():
        for direction in Direction2D:
            if (point, direction) in connections:
                continue
            base = f"{point_id(point)}:{SIDES[direction]}"
            name = base
            suffix = 2
            while name in ports:
                name = f"{base}-{suffix}"
                suffix += 1
            connections[point, direction] = name
    return points, connections, road_capacities


def build_network(points, connections, road_capacities, lane_counts, default_counts, edge_overrides, lane_overrides,
                  default_signals, signal_changes, travel_steps, travel_overrides):
    inward = {point: [None] * 4 for point in points}
    outward = {point: [None] * 4 for point in points}
    finite, starts, destinations = {}, {}, {}
    for (point, direction), neighbor in connections.items():
        if isinstance(neighbor, str):
            edge = InfiniteEdge(neighbor + ":out", point, None, direction, ())
            start = InfiniteEdge(neighbor + ":in", None, point, direction.opposite,
                                 edge_lanes((None,) * 4, lane_counts, lane_overrides.get(neighbor + ":in")))
            destinations[neighbor] = edge
            starts[neighbor] = start
            inward[point][direction] = start
        else:
            key = f"{point_id(point)}->{point_id(neighbor)}"
            counts = edge_overrides.get(key, default_counts)
            lanes = edge_lanes(counts, lane_counts, lane_overrides.get(key))
            road_key = (point, neighbor) if point < neighbor else (neighbor, point)
            capacity = road_capacities.get(road_key)
            if capacity is not None:
                capacity.lanes.extend(lanes)
            edge = FiniteEdge(key, point, neighbor, direction, lanes, capacity,
                              travel_ticks=grid_travel_ticks(travel_overrides.get(key, travel_steps)))
            finite[key] = edge
            inward[neighbor][direction.opposite] = edge
        outward[point][direction] = edge
    unknown_edges = (edge_overrides.keys() | travel_overrides.keys()) - finite.keys()
    if unknown_edges:
        raise ValueError(f"Unknown finite edges: {', '.join(sorted(unknown_edges))}")
    unknown_lanes = lane_overrides.keys() - finite.keys() - {edge.id for edge in starts.values()}
    if unknown_lanes:
        raise ValueError(f"Unknown lane layout edges: {', '.join(sorted(unknown_lanes))}")
    intersections = []
    for point in points:
        patterns, durations = signal_changes.get(point_id(point), default_signals)
        intersections.append(Intersection(point, patterns, durations, tuple(inward[point]), tuple(outward[point])))
    unknown = signal_changes.keys() - {point_id(point) for point in points}
    if unknown:
        raise ValueError(f"Unknown intersections: {', '.join(sorted(unknown))}")
    return intersections, finite, starts, destinations


def geographic_distances(shape):
    distances = []
    for a, b in zip(shape, shape[1:]):
        lat_a, lon_a = map(radians, a)
        lat_b, lon_b = map(radians, b)
        chord = sin((lat_b - lat_a) / 2) ** 2 + cos(lat_a) * cos(lat_b) * sin((lon_b - lon_a) / 2) ** 2
        distances.append(2 * 6_371_000 * asin(sqrt(min(1, chord))))
    return distances


def geographic_travel(distances, settings, direction, time_step):
    def speed_profile(key, default):
        values = settings.get(key, default)
        if isinstance(values, dict):
            values = values.get(direction, default)
        if not isinstance(values, list):
            values = [values] * len(distances)
        if len(values) != len(distances):
            raise ValueError(f"{key} must provide one speed for each road segment")
        speeds = [None if value is None else float(as_number(value, key)) for value in values]
        if any(speed is not None and speed <= 0 for speed in speeds):
            raise ValueError(f"{key} must be positive in km/h")
        return speeds

    limits = speed_profile("speed_limit_kph", None)
    averages = speed_profile("average_speed_kph", None)
    estimates = speed_profile("estimated_speed_kph", 30)
    seconds = []
    for distance, maximum, average, estimate in zip(distances, limits, averages, estimates):
        speed = min(average, maximum) if average and maximum else average or maximum or estimate or 30
        seconds.append(distance * 3.6 / speed)
    duration = max(1, ceil(sum(seconds) / float(time_step) - 1e-9))
    return {"travel_ticks": duration, "travel_seconds": tuple(seconds if direction == "forward" else seconds[::-1])}


def widen(edge, count, bay, distances, car_meters, time_step):
    """Split a road at the point where it widens and return the fork between its two parts."""
    entry = isinstance(edge, InfiniteEdge)
    meters = sum(distances)
    stop_lanes, point = edge.lanes, f"{edge.id}:fork"
    per_lane = car_count(bay, car_meters)
    for lane in stop_lanes:
        lane.vehicle_capacity = per_lane if lane.vehicle_capacity is None else min(per_lane, lane.vehicle_capacity)
    edge.road_shape = edge.shape
    before, after = (edge.shape, edge.shape) if entry else split_shape(edge.shape, distances, bay)
    ticks = approach_ticks(edge, bay, meters, time_step, entry=entry)
    approach = FiniteEdge(f"{edge.id}:approach", point, edge.head, None, stop_lanes, tail_slot=0,
                          head_slot=edge.head_slot, shape=after, travel_ticks=ticks, through=edge)
    sources = feeders([lane.movements for lane in stop_lanes], count)
    through = []
    for index in range(count):
        feeds = tuple(lane for lane, source in zip(stop_lanes, sources) if source == index)
        movements = tuple(sorted({turn for lane in feeds for turn in lane.movements}))
        capacity = None if entry else car_count(meters - bay, car_meters)
        through.append(Lane(capacity, movements=movements, feeds=feeds))
    fork = Intersection(point, (), (), (edge,), (approach,), signalized=False, fork_of=(edge.head, edge.head_slot))
    edge.lanes, edge.head, edge.head_slot = tuple(through), point, 0
    edge.shape, edge.travel_ticks, edge.approach = before, edge.travel_ticks - ticks, approach
    if not entry:  # an entry road has no measured length beyond its approach
        edge.joined = approach.joined = replace(edge, lanes=(*through, *stop_lanes))
    return fork


def build_geographic_network(geographic, lane_counts, default_counts, edge_overrides, lane_overrides, data, time_step):
    midblock_counts, turn_bay = midblock_settings(data, as_number)
    forks = []
    def coordinate(pair):
        lat, lon = (float(value) for value in pair)
        if not (-90 < lat < 90 and -180 <= lon <= 180):
            raise ValueError("Invalid geographic coordinates")
        return lat, lon

    def shape_for(raw, start, end=None):
        shape = tuple(map(coordinate, raw))
        if (len(shape) < 2 or shape[0] != start or (end is not None and shape[-1] != end)
                or any(a == b for a, b in zip(shape, shape[1:]))):
            raise ValueError("Road shape must connect its endpoints without duplicate consecutive points")
        return shape

    vehicle_length = as_number(geographic.get("average_vehicle_length_m", 4.5), "average_vehicle_length_m")
    vehicle_gap = as_number(geographic.get("vehicle_gap_m", 1.5), "vehicle_gap_m")
    if vehicle_length <= 0 or vehicle_gap < 0:
        raise ValueError("차량의 평균 길이는 양수, 정차 간격은 0 이상이어야 합니다.")
    occupied_length = float(vehicle_length + vehicle_gap)
    nodes = {node: coordinate(pair) for node, pair in geographic["nodes"].items()}
    for position in geographic.get("signal_inventory", []):
        coordinate(position)
    for position in geographic.get("place_labels", {}).values():
        coordinate(position)
    signal_nodes = geographic.get("signalized_nodes", [])
    if not isinstance(signal_nodes, list) or any(not isinstance(node, str) or node not in nodes for node in signal_nodes):
        raise ValueError("signalized_nodes must list existing geographic node IDs")
    signal_nodes = set(signal_nodes)
    inward = {node: [] for node in nodes}
    outward = {node: [] for node in nodes}
    finite, starts, destinations = {}, {}, {}
    road_ids = set()
    for road in geographic["roads"]:
        name, a, b = road["id"], road["from"], road["to"]
        oneway = road.get("oneway", 0)
        if not isinstance(name, str) or not name or name in road_ids or a == b or oneway not in (-1, 0, 1):
            raise ValueError("Invalid geographic road ID, endpoints or direction")
        road_ids.add(name)
        shape = shape_for(road["shape"], nodes[a], nodes[b])
        distances = geographic_distances(shape)
        maximum = road.get("capacity")
        if maximum is not None and (type(maximum) is not int or maximum < 1):
            raise ValueError(f"{name}: 도로의 최대 차량 수는 양의 정수여야 합니다.")
        shared_capacity = RoadCapacity(maximum) if maximum is not None else None
        per_lane = maximum if shared_capacity else max(1, floor(sum(distances) / occupied_length))
        inferred_counts = (per_lane,) * 4
        slot_a, slot_b = len(inward[a]), len(inward[b])
        for suffix, tail, head, tail_slot, head_slot, line, permitted in (
            ("forward", a, b, slot_a, slot_b, shape, oneway != -1),
            ("backward", b, a, slot_b, slot_a, shape[::-1], oneway != 1),
        ):
            edge = None
            if permitted:
                key = f"{name}:{suffix}"
                lanes = edge_lanes(edge_overrides.get(key, default_counts or inferred_counts), lane_counts,
                                   lane_overrides.get(key))
                if shared_capacity is not None:
                    shared_capacity.lanes.extend(lanes)
                edge = finite[key] = FiniteEdge(key, tail, head, None, lanes, shared_capacity, tail_slot=tail_slot,
                                               head_slot=head_slot, shape=line,
                                               **geographic_travel(distances, road, suffix, time_step))
                if widens(edge, midblock_counts.get(key), turn_bay, sum(distances), entry=False):
                    ordered = distances if suffix == "forward" else distances[::-1]
                    forks.append(widen(edge, midblock_counts[key], turn_bay, ordered, occupied_length, time_step))
                    if shared_capacity is not None:
                        shared_capacity.lanes.extend(edge.lanes)
            inward[head].append(edge and (edge.approach or edge))
            outward[tail].append(edge)
    for name, port in geographic.get("ports", {}).items():
        node = port["node"]
        shape = shape_for(port["shape"], nodes[node])
        distances = geographic_distances(shape)
        slot = len(inward[node])
        source = sink = None
        if port.get("enter", True):
            key = name + ":in"
            lanes = edge_lanes((None,) * 4, lane_counts, lane_overrides.get(key))
            source = starts[name] = InfiniteEdge(key, None, node, None, lanes, head_slot=slot, shape=shape[::-1],
                                                **geographic_travel(distances, port, "backward", time_step))
            source.entry_storage = len(lanes) * car_count(turn_bay, occupied_length)
            if widens(source, midblock_counts.get(key), turn_bay, sum(distances), entry=True):
                forks.append(widen(source, midblock_counts[key], turn_bay, distances[::-1], occupied_length, time_step))
        if port.get("exit", True):
            key = name + ":out"
            lanes = edge_lanes((None,) * 4, lane_counts, lane_overrides[key]) if key in lane_overrides else ()
            sink = destinations[name] = InfiniteEdge(key, node, None, None, lanes, tail_slot=slot, shape=shape,
                                                     **geographic_travel(distances, port, "forward", time_step))
        if source is None and sink is None:
            raise ValueError("Geographic ports must allow entry, exit or both")
        inward[node].append(source and (source.approach or source))
        outward[node].append(sink)
    unknown = (edge_overrides.keys() - finite.keys()) | (
        lane_overrides.keys() - finite.keys() - {edge.id for edge in (*starts.values(), *destinations.values())})
    if unknown:
        raise ValueError(f"Unknown geographic edge IDs: {', '.join(sorted(unknown))}")
    unknown = midblock_counts.keys() - finite.keys() - {edge.id for edge in starts.values()}
    if unknown:
        raise ValueError(f"midblock_lanes: 알 수 없는 도로 {', '.join(sorted(unknown))}")
    if not nodes or any(not inward[node] for node in nodes):
        raise ValueError("Geographic intersections require at least one connected road or port")
    intersections = []
    for node in nodes:
        size = len(inward[node])
        settings = data.get("intersections", {}).get(node, data.get("signals"))
        if node not in signal_nodes:
            patterns, durations = (), ()
        else:
            patterns, durations = cycle(settings, size) if settings is not None else default_cycle(size, 12)
        intersections.append(Intersection(node, patterns, durations, tuple(inward[node]), tuple(outward[node]),
                                          signalized=node in signal_nodes))
    intersections.extend(forks)
    return intersections, finite, starts, destinations


def load_scenario(data):
    geographic = data.get("geographic")
    configured = data.get("lane_counts", {})
    lane_counts = {"L": 1, "S": 1, "R": 1, "LS": 0, **configured}
    if (set(lane_counts) != {"L", "S", "R", "LS"}
            or any(type(n) is not int or n < 0 for n in lane_counts.values()) or not any(lane_counts.values())):
        raise ValueError("차로 수를 0 이상의 정수로 설정하고 하나 이상 남겨 주세요.")
    time_step = as_number(data.get("time_step", 1), "time_step")
    if time_step <= 0 or (geographic is not None and time_step < Fraction(1, 10)):
        raise ValueError("time_step must be positive (at least 0.1 seconds in geographic mode)")
    default_counts = capacities(data.get("lane_capacity", [5, 5, 5]), "lane_capacity")
    edge_overrides = {key: capacities(values, key) for key, values in data.get("edge_capacities", {}).items()}
    lane_overrides = data.get("edge_lanes", {})
    if (not isinstance(lane_overrides, dict)
            or any(not isinstance(lanes, list) or not lanes
                   or any(not isinstance(kind, str) or kind not in ("", "L", "S", "R", "LS", "LR", "SR", "LSR")
                          for kind in lanes)
                   for lanes in lane_overrides.values())):
        raise ValueError("edge_lanes must map an edge ID to a nonempty list of lane movements (L, S, R or combinations)")
    if geographic is None:
        midblock_settings(data, as_number)
    if geographic is not None:
        intersections, finite, starts, destinations = build_geographic_network(
            geographic, lane_counts, default_counts if "lane_capacity" in data else None,
            edge_overrides, lane_overrides, data, time_step)
    else:
        travel_steps, travel_overrides = grid_travel_settings(data)
        if "roads" in data:
            auto_ports = data.get("auto_ports", True)
            if type(auto_ports) is not bool:
                raise ValueError("auto_ports는 true 또는 false로 입력하세요.")
            points, connections, road_capacities = road_connections(
                data["roads"], data.get("ports", {}), auto_ports=auto_ports)
        else:
            rows, cols = data["rows"], data["cols"]
            points = layout_points(rows, cols, data.get("layout"))
            connections = grid_connections(rows, cols, points)
            road_capacities = {}
        default_signals = cycle(data["signals"]) if "signals" in data else default_cycle()
        signal_changes = {key: cycle(settings) for key, settings in data.get("intersections", {}).items()}
        intersections, finite, starts, destinations = build_network(
            points, connections, road_capacities, lane_counts, default_counts, edge_overrides, lane_overrides,
            default_signals, signal_changes, travel_steps, travel_overrides)

    headway = headway_ticks(as_number(data.get("discharge_seconds", DISCHARGE_SECONDS), "discharge_seconds"), time_step)
    for intersection in intersections:
        for edge in intersection.inward_edges:
            for lane in edge.lanes if edge is not None else ():
                lane.headway = headway

    inputs = []
    ids = set()
    for item in data.get("vehicles", []):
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
            roads = tuple(finite[edge] for edge in raw_path)
            path = tuple(part for road in (start, *roads) for part in (road, road.approach) if part is not None)[1:]
        except KeyError as error:
            raise ValueError(f"Vehicle {vehicle_id} refers to unknown edge {error.args[0]}") from error
        inputs.append(VehicleInput(vehicle_id, start, destination, path, time))
    settings = data.get("control")
    control = None
    policy = settings["policy"] if settings is not None else None
    if policy in BUCHEON_INPUT_IDS:
        control = BucheonControl(settings, time_step, intersections, data.get("bucheon_sites"))
    elif settings is not None and policy not in ADVANCED_POLICIES:
        control = DirectionControl(settings, time_step, geographic=geographic is not None)
        control.search_scale = search_scale(data)
    sim = Simulator(intersections, inputs, time_step, control, geographic=geographic is not None,
                    pedestrians=data.get("pedestrians", False))
    if policy in ADVANCED_POLICIES:
        if __package__:
            from .algorithms.advanced import make_control
        else:
            from algorithms.advanced import make_control
        sim.control = make_control(sim, settings)
    return sim


def route_options(intersections, start):
    pending = deque([(start, ())])
    visited = {start}
    while pending:
        incoming, path = pending.popleft()
        incoming = incoming.approach or incoming
        for outgoing in intersections[incoming.head].outward_edges:
            if outgoing is None:
                continue
            _, turn, _ = movement_between(incoming, outgoing)
            if turn is None or not any(lane.vehicle_capacity != 0 for lane in incoming.eligible_lanes(turn)):
                continue
            if isinstance(outgoing, InfiniteEdge):
                yield outgoing.id[:-4], path
            elif outgoing not in visited:
                visited.add(outgoing)
                pending.append((outgoing, (*path, outgoing.id)))


def demo_vehicles(scenario):
    sim = load_scenario({**scenario, "vehicles": []})
    intersections = {intersection.point: intersection for intersection in sim.intersections}
    starts = [edge for intersection in sim.intersections for edge in intersection.inward_edges
              if isinstance(edge, InfiniteEdge)]
    sample_count = min(len(starts), 8)
    vehicles = []
    for index in range(sample_count):
        start = starts[index * len(starts) // sample_count]
        best = max(route_options(intersections, start), key=lambda result: len(result[1]), default=None)
        if best is not None:
            destination, path = best
            vehicles.append({"id": f"V{len(vehicles) + 1}", "start": start.id[:-3],
                             "destination": destination, "path": list(path),
                             "spawn_time": float((index // 2) * sim.time_step)})
    if not vehicles:
        raise ValueError("현재 차로로 가능한 출입 경로가 없습니다.")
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
    limit = parser.add_mutually_exclusive_group()
    limit.add_argument("--max-steps", type=int, default=10000)
    limit.add_argument("--max-seconds", type=Decimal, help="stop at this elapsed time on a geographic map")
    parser.add_argument("--trace", action="store_true", help="show timed phases, moves, and arrivals")
    parser.add_argument("--json", action="store_true", help="emit structured summary and optional trace")
    args = parser.parse_args()
    if args.max_steps < 1:
        parser.error("--max-steps must be positive")
    try:
        data = json.loads(args.scenario.read_text(encoding="utf-8-sig"), parse_float=Decimal)
        simulator = load_scenario(data)
        steps = args.max_steps
        if args.max_seconds is not None:
            seconds = as_number(args.max_seconds, "max-seconds")
            if not simulator.geographic or seconds <= 0:
                raise ValueError("--max-seconds requires a geographic map and a positive duration")
            steps = int(seconds // simulator.time_step) + 1
        events = []
        on_step = None
        if args.trace:
            on_step = events.append if args.json else print_step
        summary = simulator.run(steps, on_step)
        if args.json:
            if args.trace:
                summary["trace"] = events
            print(json.dumps(summary, ensure_ascii=False))
        else:
            status = "Complete" if summary["complete"] else "Time limit reached" if simulator.geographic else "Step limit reached"
            duration = (f"{summary['last_tick_time'] or 0:g} s" if simulator.geographic else f"{summary['steps']} slices")
            print(f"{status}: {summary['arrived']}/{summary['total']} arrived in {duration} "
                  f"({summary['in_network']} in network, {summary['pending']} not spawned)")
            if summary["mean_travel_time"] is not None:
                unit = " s" if simulator.geographic else ""
                print(f"Mean travel time: {summary['mean_travel_time']:g}{unit}")
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        parser.exit(2, f"{error}\n")
    return 0 if summary["complete"] else 1


if __name__ == "__main__":
    import sys

    sys.modules.setdefault(f"{__package__}.simulator" if __package__ else "simulator", sys.modules[__name__])
    raise SystemExit(main())
