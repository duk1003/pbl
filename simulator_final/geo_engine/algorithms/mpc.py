"""Centralized model predictive control over each junction's green phases."""
from collections import defaultdict, deque
from contextlib import contextmanager
from copy import deepcopy
from heapq import nsmallest

if "." in __package__:
    from ..clearance import is_all_red, next_green_tick
    from ..headway import next_departure
    from ..signals import approach_names
    from ..simulator import FiniteEdge, Pattern
else:
    from clearance import is_all_red, next_green_tick
    from headway import next_departure
    from signals import approach_names
    from simulator import FiniteEdge, Pattern

from .greedy import throughput_rate

JOINT_BEAM_WIDTH = 4


class SignalPrograms:
    def __init__(self, intersections, green_steps):
        self.green_steps = green_steps
        self.patterns = {node.point: self.node_patterns(node) for node in intersections}

    @staticmethod
    def node_patterns(node):
        size = len(node.inward_edges)
        incoming = {i for i, edge in enumerate(node.inward_edges) if edge is not None}
        names = approach_names(node)
        paired = [({names.index(side) for side in axis}, (movement,))
                  for movement in (1, 0) for axis in ("NS", "EW")
                  if all(side in names and names.index(side) in incoming for side in axis)]
        approaches = [({side}, movements) for side in sorted(incoming) for movements in ((0, 1), (1,), (0,))]
        return tuple(Pattern(tuple(tuple(side in sides and turn in moves for turn in range(3))
                                   for side in range(size)))
                     for sides, moves in (*paired, *approaches)) or (Pattern(((False,) * 3,) * size),)

    def patterns_at(self, node):
        return self.patterns[node.point]

    def block_end(self, tick):
        return next_green_tick(tick, self.green_steps)

    def greedy_plan(self, sim):
        return tuple(self.candidate_phases(node, sim.tick)[0] for node in sim.intersections)

    def candidate_phases(self, node, tick):
        patterns = self.patterns_at(node)
        if not node.signalized:
            return (0,)
        return tuple(sorted(range(len(patterns)), key=lambda phase: self.greedy_priority(node, patterns[phase], tick)))

    def greedy_priority(self, node, pattern, tick):
        end = self.block_end(tick)
        crossings = list(project_phase_crossings(node, pattern, tick, end))
        oldest = min(((v.waiting_since, v.input_order) for v in crossings),
                     default=(float("inf"), float("inf")))
        return -throughput_rate(len(crossings), end - tick), oldest


def project_phase_crossings(node, pattern, tick, end):
    """Estimate discharge from every approach served by a phase."""
    lanes = [(side, lane) for side, edge in enumerate(node.inward_edges) if edge is not None
             for lane in edge.lanes if lane.vehicles and any(pattern.allowed[side][m] for m in lane.movements)]
    cursors = [0] * len(lanes)
    free = [lane.free_at for _, lane in lanes]
    # Capacity reservations persist across this local estimate; the rollout uses the live movement rules.
    reserved = defaultdict(int)
    for step in range(tick, end):
        if is_all_red(step):
            continue
        for i, (side, lane) in enumerate(lanes):
            queue = lane.vehicles
            if cursors[i] == len(queue) or free[i] > step:
                continue
            vehicle = queue[cursors[i]]
            movement = vehicle.route[vehicle.progression].movement
            if vehicle.queued_since > step or not pattern.allows(side, movement):
                continue
            target = vehicle.next_edge
            if isinstance(target, FiniteEdge) and target.reserve_lane(vehicle, reserved) is None:
                continue
            cursors[i] += 1
            free[i] = next_departure(free[i], step, lane.headway)
            yield vehicle


class RolloutSignals:
    policy = "mpc"

    def __init__(self, programs, intersections):
        self.programs = programs
        self.indices = {node.point: i for i, node in enumerate(intersections)}
        self.green_phases = ()

    def patterns_at(self, node):
        return self.programs.patterns_at(node)

    def phase_at(self, node, tick, choices=None):
        return self.green_phases[self.indices[node.point]] if self.green_phases else 0


class MPCControl(RolloutSignals):
    def __init__(self, sim, programs, policy, horizon):
        super().__init__(programs, sim.intersections)
        self.sim = sim
        self.policy = policy
        self.horizon = horizon
        self.next_decision = sim.tick + int(is_all_red(sim.tick))

    def phase_at(self, node, tick, choices=None):
        if tick == self.next_decision:
            self.green_phases = centralized_mpc(self.sim, self.programs, self.horizon)
            self.next_decision = self.programs.block_end(tick)
        return super().phase_at(node, tick, choices)


class Forecast:
    """Copy the live traffic once, then restore the forecast between trials."""

    def __init__(self, sim):
        self.sim = deepcopy(sim, {id(sim.control): None, id(sim.pending): deque(), id(sim.arrivals): []})
        self.lanes = tuple(lane for node in self.sim.intersections for edge in node.inward_edges
                           if edge is not None for lane in edge.lanes)

    @contextmanager
    def branch(self):
        sim = self.sim
        queues = tuple((tuple(lane.vehicles), lane.free_at) for lane in self.lanes)
        exiting = tuple(sim.exiting)
        arrivals = len(sim.arrivals)
        tick = sim.tick
        control = sim.control
        vehicles = [(v, v.progression, v.queued_since, v.arrived_at)
                    for queue in (*(cars for cars, _ in queues), exiting) for v in queue]
        try:
            yield sim
        finally:
            sim.tick = tick
            sim.control = control
            del sim.arrivals[arrivals:]
            sim.exiting[:] = exiting
            for lane, (queue, free_at) in zip(self.lanes, queues):
                lane.vehicles.clear()
                lane.vehicles.extend(queue)
                lane.free_at = free_at
            for vehicle, progression, queued_since, arrived_at in vehicles:
                vehicle.progression = progression
                vehicle.queued_since = queued_since
                vehicle.arrived_at = arrived_at


def traffic_cost(sim, event):
    moved = {vehicle for vehicle, _ in event["moved"]}
    waiting = saturated = 0
    for node in sim.intersections:
        for edge in node.inward_edges:
            if edge is None:
                continue
            ready_lanes = [lane for lane in edge.lanes if lane.vehicles]
            waiting += sum(vehicle.queued_since < sim.tick and vehicle.id not in moved
                           for lane in ready_lanes for vehicle in lane.vehicles)
            if isinstance(edge, FiniteEdge):
                saturated += any(lane.is_full() for lane in ready_lanes)
    return waiting, saturated


def rollout(sim, programs, green_phases):
    """Advance a private forecast one decision block, returning its cost."""
    sim.control = RolloutSignals(programs, sim.intersections)
    sim.control.green_phases = green_phases
    waiting = saturated = 0
    for _ in range(sim.tick, programs.block_end(sim.tick)):
        event = sim.step()
        step_wait, step_full = traffic_cost(sim, event)
        waiting += step_wait
        saturated += step_full
    return waiting, saturated


def choose_joint_phases(candidates, score):
    """Try every phase at each junction while retaining a fixed-width beam of plans."""
    beam = [tuple(options[0] for options in candidates)]
    for index, options in enumerate(candidates):
        proposals = dict.fromkeys((*plan[:index], phase, *plan[index + 1:])
                                  for plan in beam for phase in options)
        beam = nsmallest(JOINT_BEAM_WIDTH, proposals, key=score)
    return beam[0]


def centralized_mpc(sim, programs, horizon):
    """Search the first block and use the same Greedy ranking for future blocks."""
    candidates = [programs.candidate_phases(node, sim.tick) for node in sim.intersections]

    forecast = Forecast(sim)
    scores = {}

    def score(plan):
        if plan in scores:
            return scores[plan]
        with forecast.branch() as state:
            waiting, saturated = rollout(state, programs, plan)
            for _ in range(1, horizon):
                wait, full = rollout(state, programs, programs.greedy_plan(state))
                waiting += wait
                saturated += full
        scores[plan] = waiting, saturated
        return scores[plan]

    return choose_joint_phases(candidates, score)
