"""Green-phase catalog and throughput ranking shared by DP and MPC."""
from collections import defaultdict
from math import ceil

if "." in __package__:
    from ..clearance import GREEN_STEPS, is_all_red, next_green_tick
    from ..signals import approach_names
    from ..simulator import FiniteEdge, Pattern
else:
    from clearance import GREEN_STEPS, is_all_red, next_green_tick
    from signals import approach_names
    from simulator import FiniteEdge, Pattern

from .greedy import throughput_rate


MIN_PLANNED_GREEN_SECONDS = 22


def read_green_steps(settings, minimum=1, default=3):
    green_steps = settings.get("green_steps", default)
    limit = max(60, minimum)
    if type(green_steps) is not int or not 1 <= green_steps <= limit:
        raise ValueError(f"기본 녹색은 1~{limit} step으로 입력하세요.")
    return max(minimum, green_steps)


def planned_green_steps(settings, time_step):
    minimum = max(GREEN_STEPS, ceil(MIN_PLANNED_GREEN_SECONDS / time_step))
    requested = settings.get("planned_green_steps", settings.get("green_steps", minimum))
    return read_green_steps({"green_steps": requested}, minimum, minimum)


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
        return next_green_tick(tick, self.green_steps, self.green_steps)

    def greedy_plan(self, sim):
        return tuple(self.candidate_phases(node, sim.tick)[0] for node in sim.intersections)

    def candidate_phases(self, node, tick):
        patterns = self.patterns_at(node)
        if not node.signalized:
            return (0,)
        return tuple(sorted(range(len(patterns)), key=lambda phase: self.greedy_priority(node, patterns[phase], tick)))

    def greedy_priority(self, node, pattern, tick):
        end = self.block_end(tick)
        crossings = list(project_phase_crossings(node, pattern, tick, end, self.green_steps))
        oldest = min(((v.queued_since, v.input_order) for v in crossings),
                     default=(float("inf"), float("inf")))
        return -throughput_rate(len(crossings), end - tick), oldest


def project_phase_crossings(node, pattern, tick, end, cycle_green_steps):
    """Estimate discharge from every approach served by a phase."""
    lanes = [(side, lane.vehicles) for side, edge in enumerate(node.inward_edges) if edge is not None
             for lane in edge.lanes if lane.vehicles and any(pattern.allowed[side][m] for m in lane.movements)]
    cursors = [0] * len(lanes)
    # Capacity reservations persist across this local estimate; the rollout uses the live movement rules.
    reserved = defaultdict(int)
    for step in range(tick, end):
        if is_all_red(step, cycle_green_steps):
            continue
        for i, (side, queue) in enumerate(lanes):
            if cursors[i] == len(queue):
                continue
            vehicle = queue[cursors[i]]
            movement = vehicle.route[vehicle.progression].movement
            if vehicle.queued_since > step or not pattern.allows(side, movement):
                continue
            target = vehicle.next_edge
            if isinstance(target, FiniteEdge) and target.reserve_lane(vehicle, reserved) is None:
                continue
            cursors[i] += 1
            yield vehicle
