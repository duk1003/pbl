"""Limit simultaneous signal combinations and retain the best forecast states."""
from itertools import product


HORIZON = 3
STATE_LIMIT = 4


def actions(sim, points, ranks):
    if len(points) <= 2:
        for phases in product(*ranks):
            yield dict(zip(points, phases))
        return
    # Every eligible junction tries each phase, including on large grids.
    # Rotate the additional single-junction changes to avoid a fixed subset.
    for rank in range(max(map(len, ranks))):
        yield {point: order[rank % len(order)] for point, order in zip(points, ranks)}
    preferred = {point: order[0] for point, order in zip(points, ranks)}
    for offset in range(min(len(points), 8)):
        i = (sim.tick + offset) % len(points)
        if len(ranks[i]) > 1:
            yield {**preferred, points[i]: ranks[i][1]}


def retain_states(states):
    return dict(sorted(states.items(), key=lambda item: item[1][0])[:STATE_LIMIT])
