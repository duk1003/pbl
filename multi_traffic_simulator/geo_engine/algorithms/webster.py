"""Set fixed phase splits using design demand and Webster's cycle formula."""
from collections import Counter
from math import ceil

from ..simulator import FIXED_ORDER, LaneProgressDirection


def webster_programs(sim, green_steps, design_seconds, max_cycle_seconds):
    """Build fixed phase splits from aggregate design demand before the run."""
    movements = Counter((seg.intersection, seg.source, seg.movement)
                        for _, vehicle in sim.pending for seg in vehicle.route
                        if seg.movement != LaneProgressDirection.RIGHT)
    step_seconds = float(sim.time_step)
    programs = {}
    for node in sim.intersections:
        directions = [direction for direction in FIXED_ORDER if node.inward_edges[direction] is not None]
        ratios = []
        for direction in directions:
            lanes = node.inward_edges[direction].lanes
            left, straight = (movements[node.point, direction, movement] for movement in (0, 1))
            # Each eligible lane can serve at most one vehicle per simulation tick.
            critical = max(left / max(1, sum(0 in lane.movements for lane in lanes)),
                           straight / max(1, sum(1 in lane.movements for lane in lanes)),
                           (left + straight) / max(1, sum(bool({0, 1}.intersection(lane.movements))
                                                          for lane in lanes)))
            ratios.append(critical * step_seconds / design_seconds)

        lost_steps = len(directions)
        minimum = lost_steps * (green_steps + 1)
        maximum = max(minimum, ceil(max_cycle_seconds / step_seconds))
        total_ratio = sum(ratios)
        cycle = maximum
        if total_ratio < 1:
            ideal = (1.5 * lost_steps * step_seconds + 5) / (1 - total_ratio)
            cycle = min(maximum, max(minimum, ceil(ideal / step_seconds)))
        weights = ratios if total_ratio else [1] * len(directions)
        shares = [(cycle - minimum) * weight / sum(weights) for weight in weights]
        extra = [int(share) for share in shares]
        remainder = cycle - minimum - sum(extra)
        order = sorted(range(len(extra)), key=lambda i: shares[i] - extra[i], reverse=True)
        for i in order[:remainder]:
            extra[i] += 1
        programs[node.point] = tuple(phase for direction, increment in zip(directions, extra)
                                     for phase in ([direction * 2] * (green_steps + increment)
                                                   + [direction * 2 + 1]))
    return programs
