"""FIFO queues shared by the single-junction signal schedulers."""

from bisect import bisect_right
from collections import defaultdict


TURNS = ("L", "S", "R")
LANE_TYPES = (*TURNS, "LS")
DEFAULT_LANE_COUNTS = (1, 1, 1, 0)
OUTBOUND = {"L": (2, 3, 1, 0), "S": (1, 0, 3, 2), "R": (3, 2, 0, 1)}


def right_turn_directions(candidates, occupied_exits):
    return [direction for direction in candidates if OUTBOUND["R"][direction] not in occupied_exits]


def assign_shared_lanes(timeline, lane_counts):
    """Assign lanes once, in arrival order, before comparing the policies."""
    next_lane = defaultdict(int)
    next_shared = [0] * 4
    shared_count = lane_counts[3]
    assigned = {}
    for step in sorted(timeline):
        vehicles = []
        for direction, turn, car, preference in timeline[step]:
            slot = None
            dedicated = lane_counts[TURNS.index(turn)]
            shared = shared_count if turn != "R" else 0
            if preference == "LS" or (preference is None and shared
                                      and next_lane[direction, turn] % (dedicated + shared) >= dedicated):
                slot = next_shared[direction] % shared
                next_shared[direction] += 1
                assigned[car] = slot
            if preference is None:
                next_lane[direction, turn] += 1
            vehicles.append((direction, turn, car, slot))
        timeline[step] = vehicles
    return assigned


def lane_number(turn, shared_slot):
    return TURNS.index(turn) if shared_slot is None else len(TURNS) + shared_slot


class LaneQueues:
    def __init__(self, timeline, lane_counts):
        entries = defaultdict(list)
        for step in sorted(timeline):
            for rank, (direction, turn, car, *assignment) in enumerate(timeline[step]):
                slot = assignment[0] if assignment else None
                entries[direction, lane_number(turn, slot)].append((step, rank, turn, car))

        self.entries = []
        self.times = []
        self.directions = []
        self.capacities = []
        self.protected = [[] for _ in range(4)]
        self.right = {}
        for direction, number in sorted(entries):
            index = len(self.entries)
            queue = entries[direction, number]
            self.entries.append(queue)
            self.times.append([row[0] for row in queue])
            self.directions.append(direction)
            self.capacities.append(lane_counts[number] if number < len(TURNS) else 1)
            if number == TURNS.index("R"):
                self.right[direction] = index
            else:
                self.protected[direction].append(index)
        self.goal = tuple(map(len, self.entries))

    def arrived_at(self, step):
        return [bisect_right(times, step) for times in self.times]

    def protected_moves(self, direction, permitted, served, arrived):
        moves = []
        for lane in self.protected[direction]:
            head = served[lane]
            if head < arrived[lane] and self.entries[lane][head][2] in permitted:
                moves.append((lane, min(arrived[lane], head + self.capacities[lane])))
        return moves

    def add_right_turns(self, moves, served, arrived):
        if not self.right:
            return
        occupied = {OUTBOUND[self.entries[lane][served[lane]][2]][self.directions[lane]]
                    for lane, _ in moves}
        for direction in right_turn_directions(self.right, occupied):
            lane = self.right[direction]
            if served[lane] < arrived[lane]:
                moves.append((lane, min(arrived[lane], served[lane] + self.capacities[lane])))

    def independent_right_grants(self):
        grants = defaultdict(list)
        for lane in self.right.values():
            capacity = self.capacities[lane]
            departures = []
            for arrival, _, _, car in self.entries[lane]:
                step = max(arrival, departures[-capacity] + 1) if len(departures) >= capacity else arrival
                departures.append(step)
                grants[step].append(car)
        return grants

    def grant_ids(self, moves, served):
        return [row[3] for lane, end in moves for row in self.entries[lane][served[lane]:end]]


def planning_queues(timeline, lane_counts, independent_right_turns):
    queues = LaneQueues(timeline, lane_counts)
    if not independent_right_turns:
        return queues, {}
    right_grants = queues.independent_right_grants()
    if max(right_grants, default=0) > 10000:
        raise ValueError("10000단계 내에 우회전 차량 통과를 완료하지 못했습니다.")
    protected = {step: [car for car in cars if car[1] != "R"] for step, cars in timeline.items()}
    return LaneQueues(protected, lane_counts), right_grants


def include_right_grants(schedule, right_grants):
    for _ in range(len(schedule["phases"]), max(right_grants, default=0)):
        schedule["phases"].append(["R"] * 4)
        schedule["grants"].append([])
    for step, grants in right_grants.items():
        schedule["grants"][step - 1].extend(grants)
    return schedule
