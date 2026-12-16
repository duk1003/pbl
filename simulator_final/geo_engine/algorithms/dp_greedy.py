"""Use DP at the two busiest eligible junctions and Greedy at the others."""
from itertools import product
from math import ceil

if "." in __package__:
    from ..clearance import GREEN_STEPS, green_index
else:
    from clearance import GREEN_STEPS, green_index


def actions(sim, nodes, span, ranked_phases, block_end=None):
    # Recalculate on each forecast state after releasing this tick's arrivals.
    def demand(node):
        return sum(v.queued_since <= sim.tick for edge in node.inward_edges if edge
                   for lane in edge.lanes for v in lane.vehicles)

    focus = sorted(nodes, key=demand, reverse=True)
    cycle_green_steps = getattr(sim.control, "cycle_green_steps", GREEN_STEPS)
    block = green_index(sim.tick, cycle_green_steps) // span
    background = {node.point: sim.control.choose(node, block, sim.tick) for node in focus[2:]}
    focus = focus[:2]
    ranks = [ranked_phases(node) for node in focus]
    if block_end is not None:
        movements = reachable_movements(sim, focus, block_end)
        ranks = [distinct_phases(sim.control.patterns_at(node), order, movements[node.point])
                 for node, order in zip(focus, ranks)]
    for phases in product(*ranks):
        yield {**background, **{node.point: phase for node, phase in zip(focus, phases)}}


def reachable_movements(sim, nodes, end):
    """Collect movements that could reach the two DP junctions before the block ends."""
    movements = {node.point: set() for node in nodes}

    def trace(vehicle, ready):
        for index in range(vehicle.progression, len(vehicle.route)):
            if ready >= end:
                break
            segment = vehicle.route[index]
            if segment.intersection in movements:
                movements[segment.intersection].add((segment.source, segment.movement))
            if index < len(vehicle.path):
                ready += max(1, vehicle.path[index].travel_ticks)

    for node in sim.intersections:
        for edge in node.inward_edges:
            if edge is not None:
                for lane in edge.lanes:
                    for vehicle in lane.vehicles:
                        trace(vehicle, max(sim.tick, vehicle.queued_since))
    for release, vehicle in sim.pending:
        spawn = ceil(release / sim.time_step)
        if spawn >= end:
            break
        trace(vehicle, spawn + vehicle.start.travel_ticks)
    return {point: sorted(options) for point, options in movements.items()}


def distinct_phases(patterns, ranked, movements):
    """Keep the best-ranked representative of each equivalent permission mask."""
    phases = {}
    for phase in ranked:
        pattern = patterns[phase]
        permissions = tuple(pattern.allows(side, turn) for side, turn in movements)
        # Geographic right turns can also depend on whether any movement has green.
        key = (any(any(row) for row in pattern.allowed), permissions)
        phases.setdefault(key, phase)
    return phases.values()
