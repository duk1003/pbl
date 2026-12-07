"""Signal controllers: the algorithms that choose each intersection's next phase.

To add an algorithm, subclass ``SignalController``, implement ``decide`` and
register it with ``@register("name")``. Scenarios then select it with
``"control": {"policy": "name", ...}``; extra keys in ``control`` reach the
controller as ``self.settings``.

The simulator owns timing and safety. It asks for a decision only when an
intersection's current phase has ended, runs the phase's stages in order, and
rejects decisions that break a constraint (unknown phase, bad durations, a
phase shorter than the pedestrian walk time). A controller only reads the
network through ``TrafficView`` and must not change queues or vehicles.

Two kinds of algorithm fit:

* dynamic (online): look at the current queues in ``decide``;
* static (offline): every arrival is known in advance through
  ``view.upcoming()``, so ``plan`` can compute a whole schedule once and
  ``decide`` replays it.

``plan`` and ``decide`` are timed separately and reported in the summary
under ``controller`` to compare computational cost.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections import defaultdict
from dataclasses import dataclass

from simulator import FiniteEdge, LaneProgressDirection, turn_target


@dataclass(frozen=True)
class Decision:
    """Run ``phase`` next. ``durations`` overrides its stage lengths in steps.

    ``durations`` must have one non-negative integer per stage of the phase
    (zero skips a stage). ``None`` keeps the lengths from the scenario.
    """
    phase: int
    durations: tuple[int, ...] | None = None


CONTROLLERS: dict[str, type[SignalController]] = {}


def register(name):
    def add(cls):
        cls.name = name
        CONTROLLERS[name] = cls
        return cls
    return add


class SignalController(ABC):
    name = ""

    def __init__(self, settings, phases):
        self.settings = settings  # the scenario's "control" object
        self.phases = phases      # tuple of simulator.Phase, indexed by Decision.phase

    def plan(self, view):
        """Called once before the first step. Static algorithms precompute here."""

    @abstractmethod
    def decide(self, view, due):
        """Return {intersection.point: Decision or phase index} for every intersection in ``due``."""


class TrafficView:
    """Read-only access to the network for controllers."""

    def __init__(self, sim):
        self._sim = sim

    @property
    def tick(self):
        return self._sim.tick

    @property
    def time(self):
        return self._sim.tick * self._sim.time_step

    @property
    def time_step(self):
        return self._sim.time_step

    @property
    def intersections(self):
        return self._sim.intersections

    @property
    def phases(self):
        return self._sim.control.phases

    def current(self, intersection):
        """(phase index, steps since it started) or None before the first decision."""
        active = self._sim.control.active.get(intersection.point)
        return None if active is None else (active.phase, self.tick - active.started)

    @staticmethod
    def movement(vehicle):
        """The turn ``vehicle`` makes at the intersection it is queued at."""
        return vehicle.route[vehicle.progression].movement

    def lanes(self, intersection, direction):
        return intersection.inward_edges[direction].lanes

    def at_stop_line(self, vehicle):
        """Whether ``vehicle`` has reached the stop line; otherwise it is still driving along the road."""
        return vehicle.ready_at <= self.tick

    def queue(self, intersection, direction, movement=None):
        """Vehicles waiting at the stop line of the approach from ``direction``, optionally only those making ``movement``."""
        return sum(1 for lane in self.lanes(intersection, direction) for vehicle in lane.vehicles
                   if self.at_stop_line(vehicle) and (movement is None or self.movement(vehicle) == movement))

    def approaching(self, intersection, direction):
        """(steps until it reaches the stop line, vehicle) for vehicles still driving on the approach from ``direction``."""
        return [(vehicle.ready_at - self.tick, vehicle) for lane in self.lanes(intersection, direction)
                for vehicle in lane.vehicles if not self.at_stop_line(vehicle)]

    @staticmethod
    def travel_steps(intersection, direction):
        """Steps a vehicle drives along the approach from ``direction`` before reaching the stop line."""
        return intersection.inward_edges[direction].travel_steps

    def heads(self, intersection):
        """(direction, lane, vehicle, movement) for the first vehicle of every lane, if it is at the stop line."""
        return [(direction, lane, lane.vehicles[0], self.movement(lane.vehicles[0]))
                for direction, edge in enumerate(intersection.inward_edges)
                for lane in edge.lanes if lane.vehicles and self.at_stop_line(lane.vehicles[0])]

    @staticmethod
    def can_enter(vehicle):
        """Whether the road ``vehicle`` turns into has room for it now."""
        return vehicle.next_edge.may_put(vehicle)

    def downstream_queue(self, intersection, direction, movement):
        """Vehicles on the road reached by turning ``movement`` from ``direction``, driving or waiting; 0 for an exit."""
        edge = intersection.outward_edges[turn_target(direction, movement)]
        return sum(len(lane.vehicles) for lane in edge.lanes) if isinstance(edge, FiniteEdge) else 0

    def waited(self, vehicle):
        """Steps since ``vehicle`` joined its current queue."""
        return self.tick - vehicle.queued_since

    def upcoming(self):
        """(spawn time, vehicle) for vehicles not yet in the network, earliest first."""
        return list(self._sim.pending)


@register("round_robin")
class RoundRobin(SignalController):
    """Fixed-time control: phases in order, including empty ones."""

    def __init__(self, settings, phases):
        super().__init__(settings, phases)
        self.served = defaultdict(int)

    def decide(self, view, due):
        decisions = {}
        for intersection in due:
            decisions[intersection.point] = self.served[intersection.point] % len(self.phases)
            self.served[intersection.point] += 1
        return decisions


class QueueController(SignalController):
    """Shared helpers for controllers that rank phases by the current queues."""

    def ready_queues(self, view, intersection, phase):
        # A blocked head must not keep winning FIFO's age comparison and
        # hold every other approach at red indefinitely.
        return [(direction, lane.vehicles) for direction, lane, vehicle, movement in view.heads(intersection)
                if phase.allows(direction, movement) and view.can_enter(vehicle)]

    @staticmethod
    def oldest(queues):
        return min(((queue[0].queued_since, queue[0].input_order) for _, queue in queues),
                   default=(float("inf"), float("inf")))

    def decide(self, view, due):
        return {intersection.point: min((self.rank(view, intersection, index, phase), index)
                                        for index, phase in enumerate(self.phases))[1]
                for intersection in due}

    @abstractmethod
    def rank(self, view, intersection, index, phase):
        """Smaller is better."""


@register("fifo")
class Fifo(QueueController):
    """Serve the phase whose ready head vehicle has waited longest."""

    def rank(self, view, intersection, index, phase):
        return self.oldest(self.ready_queues(view, intersection, phase))


@register("greedy")
class Greedy(QueueController):
    """Serve the phase that would let the most vehicles through during its stages."""

    def rank(self, view, intersection, index, phase):
        queues = self.ready_queues(view, intersection, phase)
        cursors = [0] * len(queues)
        reservations = defaultdict(int)
        served = 0
        offset = 0
        for stage in phase.stages:
            for _ in range(stage.duration):
                for i, (direction, queue) in enumerate(queues):
                    if cursors[i] == len(queue):
                        continue
                    vehicle = queue[cursors[i]]
                    if vehicle.ready_at > view.tick + offset:
                        continue  # still driving; it may reach the stop line later in the phase
                    if not stage.pattern.allows(direction, view.movement(vehicle)):
                        continue
                    target = vehicle.next_edge
                    if isinstance(target, FiniteEdge):
                        lane = target.receiving_lane(vehicle, reservations)
                        if lane is None:
                            continue
                        reservations[lane] += 1
                    cursors[i] += 1
                    served += 1
                offset += 1
        return -served, self.oldest(queues)


@register("max_pressure")
class MaxPressure(QueueController):
    """Serve the phase with the largest sum of w * (Q_in - Q_out) over its movements.

    Q_in counts vehicles on the approach making the movement, Q_out the
    vehicles already on the road the movement leads to (0 for an exit), and w
    the lanes on the approach that serve the movement. Right turns are not
    signal-controlled and are left out. A phase in which no head vehicle can
    move ranks below every phase in which one can; otherwise a blocked queue
    can hold the highest pressure forever. Ties go to the oldest ready head.
    """

    def rank(self, view, intersection, index, phase):
        ready = self.ready_queues(view, intersection, phase)
        pressure = 0
        for direction in range(4):
            for movement in (LaneProgressDirection.LEFT, LaneProgressDirection.STRAIGHT):
                if not phase.allows(direction, movement):
                    continue
                weight = sum(movement in lane.movements for lane in view.lanes(intersection, direction))
                pressure += weight * (view.queue(intersection, direction, movement)
                                      - view.downstream_queue(intersection, direction, movement))
        return not ready, -pressure, self.oldest(ready)
