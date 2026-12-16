"""Score phases by projected crossings per unit of signal time."""
from collections import defaultdict
from fractions import Fraction

if "." in __package__:
    from ..clearance import is_all_red, next_green_tick
else:
    from clearance import is_all_red, next_green_tick


def throughput_rate(crossings, signal_steps):
    # Each step has the same duration within a run, so vehicles per step and hour rank phases identically.
    return Fraction(crossings, signal_steps)


def grid_throughput(queues, pattern, tick, end, finite_edge_type):
    score = 0
    cursors = [0] * len(queues)
    reservations = defaultdict(int)
    for step in range(tick, end):
        if is_all_red(step):
            continue
        for i, (direction, queue) in enumerate(queues):
            if cursors[i] == len(queue):
                continue
            vehicle = queue[cursors[i]]
            if not pattern.allows(direction, vehicle.route[vehicle.progression].movement):
                continue
            target = vehicle.next_edge
            if isinstance(target, finite_edge_type):
                lane = target.receiving_lane(vehicle, reservations)
                if lane is None:
                    continue
                reservations[lane] += 1
            cursors[i] += 1
            score += 1
    return score


def projected_crossings(control, intersection, direction, queues, tick, finite_edge_type):
    cursors = [0] * len(queues)
    reservations = defaultdict(int)
    patterns = control.patterns_for(len(intersection.inward_edges))
    steps = (step for step in range(tick, next_green_tick(tick, len(control.block))) if not is_all_red(step))
    for step, offset in zip(steps, control.block):
        pattern = patterns[direction * control.phase_count + offset]
        for i, queue in enumerate(queues):
            if cursors[i] == len(queue):
                continue
            vehicle = queue[cursors[i]]
            movement = vehicle.route[vehicle.progression].movement
            if vehicle.queued_since > step or not pattern.allows(direction, movement):
                continue
            target = vehicle.next_edge
            if isinstance(target, finite_edge_type) and target.reserve_lane(vehicle, reservations) is None:
                continue
            cursors[i] += 1
            yield vehicle
