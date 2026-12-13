"""Project the number of crossings available under a green phase or pattern."""
from collections import defaultdict


def grid_throughput(queues, pattern, duration, finite_edge_type):
    score = 0
    cursors = [0] * len(queues)
    reservations = defaultdict(int)
    for _ in range(duration):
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
    for elapsed, offset in enumerate(control.block):
        pattern = patterns[direction * control.phase_count + offset]
        for i, queue in enumerate(queues):
            if cursors[i] == len(queue):
                continue
            vehicle = queue[cursors[i]]
            movement = vehicle.route[vehicle.progression].movement
            if vehicle.queued_since > tick + elapsed or not pattern.allows(direction, movement):
                continue
            target = vehicle.next_edge
            if isinstance(target, finite_edge_type) and target.reserve_lane(vehicle, reservations) is None:
                continue
            cursors[i] += 1
            yield vehicle
