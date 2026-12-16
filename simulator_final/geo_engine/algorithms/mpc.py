"""Centralized model predictive control over each junction's green phases."""
from collections import deque
from contextlib import contextmanager
from copy import deepcopy
from heapq import nsmallest

if "." in __package__:
    from ..clearance import next_green_tick
    from ..simulator import FiniteEdge
else:
    from clearance import next_green_tick
    from simulator import FiniteEdge

from .phase_programs import SignalPrograms

JOINT_BEAM_WIDTH = 4


class RolloutSignals:
    policy = "mpc"

    def __init__(self, programs, intersections):
        self.programs = programs
        self.cycle_green_steps = programs.green_steps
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
        self.next_decision = next_green_tick(sim.tick, 0, self.cycle_green_steps)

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
        queues = tuple(tuple(lane.vehicles) for lane in self.lanes)
        exiting = tuple(sim.exiting)
        arrivals = len(sim.arrivals)
        tick = sim.tick
        control = sim.control
        vehicles = [(v, v.progression, v.queued_since, v.arrived_at)
                    for queue in (*queues, exiting) for v in queue]
        try:
            yield sim
        finally:
            sim.tick = tick
            sim.control = control
            del sim.arrivals[arrivals:]
            sim.exiting[:] = exiting
            for lane, queue in zip(self.lanes, queues):
                lane.vehicles.clear()
                lane.vehicles.extend(queue)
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
