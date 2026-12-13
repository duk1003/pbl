"""Centralized model predictive control for the signal experiment."""
from collections import deque
from contextlib import contextmanager
from copy import deepcopy
from itertools import product

from ..simulator import DirectionControl, FiniteEdge


MPC_CANDIDATE_MODES = ("all", "greedy", "max_pressure")


class SignalPrograms:
    """Use the engine's combined straight/left phase followed by one clearance tick."""

    def __init__(self, green_steps):
        settings = {"pattern": "combined_only", "first": green_steps}
        self.greedy = DirectionControl({**settings, "policy": "greedy"})
        self.pressure = DirectionControl({**settings, "policy": "max_pressure"})
        self.block_steps = len(self.pressure.block)
        self.phase_count = self.pressure.phase_count
        self.patterns_for = self.pressure.patterns_for

    def phase(self, direction, tick):
        return direction * self.phase_count + self.pressure.block[tick % self.block_steps]

    def baseline(self, sim, policy="max_pressure"):
        control = self.greedy if policy == "greedy" else self.pressure
        return tuple(control.choose(node, sim.tick // self.block_steps) for node in sim.intersections)

    def candidate_directions(self, node, tick, mode, previous):
        if mode == "all":
            return tuple(direction for direction, edge in enumerate(node.inward_edges) if edge is not None)

        control = self.greedy if mode == "greedy" else self.pressure
        ranked = tuple(score[-1] for score in sorted(control.direction_priorities(node, tick)))
        if len(ranked) < 2:
            return ranked
        preferred, runner_up = ranked[:2]
        alternate = previous if previous in ranked[1:] else runner_up
        return preferred, alternate


class RolloutSignals:
    policy = "mpc"

    def __init__(self, programs, intersections):
        self.programs = programs
        self.patterns_for = programs.patterns_for
        self.indices = {node.point: i for i, node in enumerate(intersections)}
        self.directions = ()

    def patterns_at(self, node):
        return self.patterns_for(len(node.inward_edges))

    def phase_at(self, node, tick):
        return self.programs.phase(self.directions[self.indices[node.point]], tick)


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


def rollout(sim, programs, directions):
    """Advance a private forecast one decision block, returning its cost."""
    sim.control = RolloutSignals(programs, sim.intersections)
    sim.control.directions = directions
    waiting = saturated = 0
    for _ in range(programs.block_steps):
        event = sim.step()
        step_wait, step_full = traffic_cost(sim, event)
        waiting += step_wait
        saturated += step_full
    return waiting, saturated


def centralized_mpc(sim, programs, horizon, previous, candidate_mode="max_pressure"):
    """Enumerate joint first actions; use Max Pressure for the remaining blocks."""
    candidates = [programs.candidate_directions(node, sim.tick, candidate_mode,
                                               previous[index] if previous is not None else None)
                  for index, node in enumerate(sim.intersections)]

    forecast = Forecast(sim)
    best_score = best_plan = None
    for directions in product(*candidates):
        with forecast.branch() as state:
            waiting, saturated = rollout(state, programs, directions)
            for _ in range(1, horizon):
                wait, full = rollout(state, programs, programs.baseline(state))
                waiting += wait
                saturated += full
        score = waiting, saturated
        if best_score is None or score < best_score:
            best_score, best_plan = score, directions
    return best_plan
