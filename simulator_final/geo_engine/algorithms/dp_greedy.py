"""Use DP at the two busiest eligible junctions and Greedy at the others."""
from itertools import product

if "." in __package__:
    from ..clearance import green_index
else:
    from clearance import green_index


def actions(sim, nodes, span, ranked_phases):
    # Recalculate on each forecast state after releasing this tick's arrivals.
    def demand(node):
        return sum(v.queued_since <= sim.tick for edge in node.inward_edges if edge
                   for lane in edge.lanes for v in lane.vehicles)

    focus = sorted(nodes, key=demand, reverse=True)
    background = {node.point: sim.control.choose(node, green_index(sim.tick) // span, sim.tick) for node in focus[2:]}
    focus = focus[:2]
    for phases in product(*(ranked_phases(node) for node in focus)):
        yield {**background, **{node.point: phase for node, phase in zip(focus, phases)}}
