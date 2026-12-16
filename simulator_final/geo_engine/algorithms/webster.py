"""Set fixed phase splits using design demand and Webster's cycle formula."""
from collections import Counter
from math import ceil

if "." in __package__:
    from ..clearance import count_all_red, green_index, next_green_tick
    from ..simulator import DirectionControl, FIXED_ORDER, LaneProgressDirection
else:
    from clearance import count_all_red, green_index, next_green_tick
    from simulator import DirectionControl, FIXED_ORDER, LaneProgressDirection


class WebsterControl:
    policy = "webster"

    def __init__(self, sim, green_steps, design_seconds, max_cycle_seconds):
        settings = {"policy": "greedy", "pattern": "combined_only", "first": green_steps}
        self.patterns_for = DirectionControl(settings).patterns_for
        self.schedules = webster_programs(sim, green_steps, design_seconds, max_cycle_seconds)

    def patterns_at(self, node):
        return self.patterns_for(len(node.inward_edges))

    def phase_at(self, node, tick, choices=None):
        schedule = self.schedules[node.point]
        return schedule[green_index(tick) % len(schedule)]


def webster_programs(sim, green_steps, design_seconds, max_cycle_seconds):
    """Build fixed phase splits from aggregate design demand before the run."""
    movements = Counter((seg.intersection, seg.source, seg.movement)
                        for _, vehicle in sim.pending for seg in vehicle.route
                        if seg.movement != LaneProgressDirection.RIGHT)
    step_seconds = float(sim.time_step)
    programs = {}
    for node in sim.intersections:
        if not node.signalized:
            continue
        order = range(len(node.inward_edges)) if isinstance(node.point, str) else FIXED_ORDER
        directions = [direction for direction in order if node.inward_edges[direction] is not None]
        if not directions:
            programs[node.point] = (0,)
            continue
        ratios = []
        for direction in directions:
            lanes = node.inward_edges[direction].lanes
            left, straight = (movements[node.point, direction, movement] for movement in (0, 1))
            # Each eligible lane can serve at most one vehicle per discharge headway.
            critical = max(left / max(1, sum(0 in lane.movements for lane in lanes)),
                           straight / max(1, sum(1 in lane.movements for lane in lanes)),
                           (left + straight) / max(1, sum(bool({0, 1}.intersection(lane.movements))
                                                          for lane in lanes)))
            ratios.append(critical * float(lanes[0].headway) * step_seconds / design_seconds)

        minimum_green = len(directions) * green_steps
        minimum = next_green_tick(0, minimum_green)
        lost_steps = count_all_red(0, minimum)
        maximum = max(minimum, ceil(max_cycle_seconds / step_seconds))
        total_ratio = sum(ratios)
        cycle = maximum
        if total_ratio < 1:
            ideal = (1.5 * lost_steps * step_seconds + 5) / (1 - total_ratio)
            cycle = min(maximum, max(minimum, ceil(ideal / step_seconds)))
        weights = ratios if total_ratio else [1] * len(directions)
        available_green = green_index(cycle)
        shares = [(available_green - minimum_green) * weight / sum(weights) for weight in weights]
        extra = [int(share) for share in shares]
        remainder = available_green - minimum_green - sum(extra)
        order = sorted(range(len(extra)), key=lambda i: shares[i] - extra[i], reverse=True)
        for i in order[:remainder]:
            extra[i] += 1
        programs[node.point] = tuple(direction for direction, increment in zip(directions, extra)
                                     for _ in range(green_steps + increment))
    return programs
