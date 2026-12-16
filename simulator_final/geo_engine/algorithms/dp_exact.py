"""Search the feasible signal plans through the deadline with resource bounds."""
from itertools import product
from math import ceil


class PlanningError(ValueError):
    """The search found no feasible plan or could not establish optimality."""


LIMIT_MESSAGE = "정확한 DP 탐색 한도 초과 · 설정의 탐색 한도 배수를 늘리거나 차량 수를 줄여 주세요."


def transition_limit(state_size, scale=1):
    return min(100000, 6000000 // state_size) * scale


def check_state_limit(states, state_size, history_size, scale=1):
    if (len(states) + 1) * (state_size + history_size) > 400000 * scale:
        raise PlanningError(LIMIT_MESSAGE)


def completed_plan(best_complete, start, end, tick_for_block):
    if best_complete is None:
        raise PlanningError(f"정확한 DP · {end}단계 내 완주 불가")
    return {tick_for_block(start, i): action for i, action in enumerate(best_complete[1])}


def reachable_arms(sim, vehicles, end):
    """Optimistic arrival bounds allow equivalent idle signals to share a branch."""
    arms = set()
    for v in vehicles:
        if v.entered_at is None or v.has_arrived:
            continue
        ready = max(sim.tick, v.queued_since)
        for index in range(v.progression, len(v.route)):
            if ready >= end:
                break
            segment = v.route[index]
            arms.add((segment.intersection, segment.source))
            if index < len(v.path):
                ready += max(1, v.path[index].travel_ticks)
    for release, v in sim.pending:
        if ceil(release / sim.time_step) >= end:
            break
        # Future spawns may enter any later segment of their fixed route.
        arms.update((segment.intersection, segment.source) for segment in v.route)
    return arms


def actions(planner, nodes, points, ranks):
    s = planner.sim
    if planner.blocks:
        reachable = reachable_arms(s, planner.vehicles, planner.decision_tick(s.tick))
        for i, node in enumerate(nodes):
            live = [arm for arm in ranks[i] if (node.point, arm) in reachable]
            idle = [arm for arm in ranks[i] if (node.point, arm) not in reachable]
            ranks[i] = live + idle[:1]
    else:
        # One-tick phases with no eligible head have identical successors.
        for i, node in enumerate(nodes):
            heads = [(direction, lane.vehicles[0]) for direction, edge in enumerate(node.inward_edges)
                     for lane in edge.lanes if lane.vehicles]
            distinct = {}
            for phase in ranks[i]:
                if s.control.durations[phase] > 1:
                    distinct[phase] = phase
                    continue
                allowed = tuple(v.input_order for direction, v in heads
                                if s.control.patterns[phase].allows(direction, v.route[v.progression].movement))
                distinct.setdefault(allowed, phase)
            ranks[i] = list(distinct.values())
    for phases in product(*ranks):
        yield dict(zip(points, phases))
