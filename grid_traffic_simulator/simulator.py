"""Simulate finite lane queues and traffic signals on a road network."""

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
POLICIES = ("fifo", "greedy", "round_robin")
STAGES = {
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


@dataclass(eq=False)
class RoadCapacity:
    limit: int
    lanes: list[Lane] = field(default_factory=list)

    def is_full(self, reserved=0):
        return sum(len(lane.vehicles) for lane in self.lanes) + reserved >= self.limit


@dataclass(eq=False)
class FiniteEdge(Edge):
    road_capacity: RoadCapacity | None = None

    def receiving_lane(self, vehicle, reservations=None):
        # The next lane is chosen for the turn at this edge's head.
        reservations = reservations or {}
        capacity = self.road_capacity
        if capacity is not None and capacity.is_full(reservations.get(capacity, 0)):
            return None
        return self.pick_lane(vehicle.route[vehicle.progression + 1].movement, reservations)

    def reserve_lane(self, vehicle, reservations):
        lane = self.receiving_lane(vehicle, reservations)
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
        return bisect_right(self._phase_ends, now % self._phase_ends[-1])


class DirectionControl:
    def __init__(self, settings):
        self.policy = settings["policy"]
        pattern = settings.get("pattern", "straight_first")
        stages = STAGES.get(pattern)
        if self.policy not in POLICIES or stages is None:
            raise ValueError("신호 알고리즘 또는 패턴을 확인하세요.")
        if pattern == "none":
            self.block = (0,)
        else:
            durations = tuple(settings.get(key, 1) for key in ("first", "second")[:len(stages)])
            if any(type(duration) is not int or not 1 <= duration <= 60 for duration in durations):
                raise ValueError("신호 구간 길이는 1~60단계의 정수여야 합니다.")
            self.block = tuple(index for index, duration in enumerate(durations)
                               for _ in range(duration)) + (len(stages),)
            stages = (*stages, ())
        self.phase_count = len(stages)
        self.patterns = tuple(
            Pattern(tuple(tuple(direction == source and movement in allowed
                                for movement in LaneProgressDirection) for direction in Direction2D))
            for source in Direction2D for allowed in stages)
        self.directions = {}

    def phase_at(self, intersection, tick):
        block, offset = divmod(tick, len(self.block))
        if offset == 0:
            self.directions[intersection.point] = self.choose(intersection, block)
        return self.directions[intersection.point] * self.phase_count + self.block[offset]

    def choose(self, intersection, block):
        if self.policy == "round_robin":
            return FIXED_ORDER[block % len(FIXED_ORDER)]
        options = []
        for direction, edge in enumerate(intersection.inward_edges):
            queues = [lane.vehicles for lane in edge.lanes if lane.vehicles
                      and lane.vehicles[0].route[lane.vehicles[0].progression].movement != LaneProgressDirection.RIGHT]
            oldest = min(((q[0].queued_since, q[0].input_order) for q in queues),
                         default=(float("inf"), float("inf")))
            score = 0
            if self.policy == "greedy":
                cursors = [0] * len(queues)
                reservations = defaultdict(int)
                for offset in self.block:
                    pattern = self.patterns[direction * self.phase_count + offset]
                    for i, queue in enumerate(queues):
                        if cursors[i] == len(queue):
                            continue
                        vehicle = queue[cursors[i]]
                        if not pattern.allows(direction, vehicle.route[vehicle.progression].movement):
                            continue
                        target = vehicle.next_edge
                        if isinstance(target, FiniteEdge):
                            if target.reserve_lane(vehicle, reservations) is None:
                                continue
                        cursors[i] += 1
                        score += 1
            options.append((-score, oldest, direction))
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
    def __init__(self, intersections, inputs, time_step, control):
        self.intersections = intersections
        self.time_step = time_step
        self.control = control
        self.tick = 0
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

    def step(self):
        now = self.tick * self.time_step
        spawned = []
        while self.pending and self.pending[0][0] <= now:
            _, vehicle = self.pending.popleft()
            vehicle.start.spawn(vehicle, now, self.tick)
            spawned.append(vehicle.id)

        candidates, right_turns = [], []
        phases = {}
        for intersection in self.intersections:
            phase = self.control.phase_at(intersection, self.tick) if self.control else intersection.phase_at(now)
            phases[point_id(intersection.point)] = phase
            pattern = (self.control.patterns if self.control else intersection.patterns)[phase]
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
                lane = target.reserve_lane(vehicle, reservations) if isinstance(target, FiniteEdge) else None
                if isinstance(target, FiniteEdge) and lane is None:
                    blocked.append((vehicle.id, target.id))
                    continue
                accepted.append((move, lane))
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
        return {"time": float(now), "phases": phases, "spawned": spawned, "moved": moved,
                "blocked": blocked, "yielded": yielded, "arrived": arrived}

    def run(self, max_steps, on_step=None):
        for _ in range(max_steps):
            if self.complete:
                break
            event = self.step()
            if on_step is not None:
                on_step(event)
        durations = [vehicle.arrived_at - vehicle.entered_at + self.time_step for vehicle in self.arrivals]
        return {
            "complete": self.complete,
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


def default_cycle():
    matrices = [Pattern(tuple((direction == source,) * 3 for direction in Direction2D))
                for source in Direction2D]
    return tuple(matrices), (Fraction(1),) * len(matrices)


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


def road_connections(roads, ports):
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
    for point in points:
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


def build_network(points, connections, road_capacities, lane_counts, default_counts, edge_overrides,
                  default_signals, signal_changes):
    inward = {point: [None] * 4 for point in points}
    outward = {point: [None] * 4 for point in points}
    finite, starts, destinations = {}, {}, {}
    for (point, direction), neighbor in connections.items():
        if isinstance(neighbor, str):
            edge = InfiniteEdge(neighbor + ":out", point, None, direction, ())
            start = InfiniteEdge(neighbor + ":in", None, point, direction.opposite,
                                 edge_lanes((None,) * 4, lane_counts))
            destinations[neighbor] = edge
            starts[neighbor] = start
            inward[point][direction] = start
        else:
            key = f"{point_id(point)}->{point_id(neighbor)}"
            counts = edge_overrides.get(key, default_counts)
            lanes = edge_lanes(counts, lane_counts)
            road_key = (point, neighbor) if point < neighbor else (neighbor, point)
            capacity = road_capacities.get(road_key)
            if capacity is not None:
                capacity.lanes.extend(lanes)
            edge = FiniteEdge(key, point, neighbor, direction, lanes, capacity)
            finite[key] = edge
            inward[neighbor][direction.opposite] = edge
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
    if "roads" in data:
        points, connections, road_capacities = road_connections(data["roads"], data.get("ports", {}))
    else:
        rows, cols = data["rows"], data["cols"]
        points = layout_points(rows, cols, data.get("layout"))
        connections = grid_connections(rows, cols, points)
        road_capacities = {}
    configured = data.get("lane_counts", {})
    lane_counts = {"L": 1, "S": 1, "R": 1, "LS": 0, **configured}
    if (set(lane_counts) != {"L", "S", "R", "LS"}
            or any(type(n) is not int or n < 0 for n in lane_counts.values()) or not any(lane_counts.values())):
        raise ValueError("차로 수를 0 이상의 정수로 설정하고 하나 이상 남겨 주세요.")
    time_step = as_number(data.get("time_step", 1), "time_step")
    if time_step <= 0:
        raise ValueError("time_step must be positive")
    default_counts = capacities(data.get("lane_capacity", [5, 5, 5]), "lane_capacity")
    edge_overrides = {key: capacities(values, key) for key, values in data.get("edge_capacities", {}).items()}
    default_signals = cycle(data["signals"]) if "signals" in data else default_cycle()
    signal_changes = {key: cycle(settings) for key, settings in data.get("intersections", {}).items()}
    intersections, finite, starts, destinations = build_network(
        points, connections, road_capacities, lane_counts, default_counts, edge_overrides, default_signals, signal_changes)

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
            path = tuple(finite[edge] for edge in raw_path)
        except KeyError as error:
            raise ValueError(f"Vehicle {vehicle_id} refers to unknown edge {error.args[0]}") from error
        inputs.append(VehicleInput(vehicle_id, start, destination, path, time))
    control = DirectionControl(data["control"]) if "control" in data else None
    return Simulator(intersections, inputs, time_step, control)


def route_options(intersections, start):
    pending = deque([(start, ())])
    visited = {start}
    while pending:
        incoming, path = pending.popleft()
        source = incoming.direction.opposite
        for outgoing in intersections[incoming.head].outward_edges:
            turn = (source + 3 - outgoing.direction) % 4
            if turn == 3 or not any(lane.vehicle_capacity != 0 for lane in incoming.eligible_lanes(turn)):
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
            status = "Complete" if summary["complete"] else "Step limit reached"
            print(f"{status}: {summary['arrived']}/{summary['total']} arrived in {summary['steps']} slices "
                  f"({summary['in_network']} queued, {summary['pending']} not spawned)")
            if summary["mean_travel_time"] is not None:
                print(f"Mean travel time: {summary['mean_travel_time']:g}")
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
        parser.exit(2, f"{error}\n")
    return 0 if summary["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
