"""Bucheon time-of-day plans fitted to observed phase markers."""
from bisect import bisect_right
from dataclasses import dataclass
from itertools import accumulate
from math import atan2, ceil, cos, degrees, floor, radians
import re

if __package__:
    from .clearance import green_index, is_all_red, next_green_tick
else:
    from clearance import green_index, is_all_red, next_green_tick

POLICY = "bucheon_tod"
# Previously exported scenarios used the old identifier. All loads use the TOD schedule.
BUCHEON_INPUT_IDS = (POLICY, "bucheon_adaptive")
MIN_GREEN_SECONDS = 6
CHANGE_SECONDS = 4
# Monday calibration: (phase-1 offset from sample start, four stage durations
# including change intervals). Sunday is reserved for evaluation.
PROFILES = {
    "A": ((8, (69, 23, 51, 27)), (73, (62, 23, 49, 26)), (48, (69, 23, 51, 27)), (67, (52, 23, 49, 26))),
    "B": ((105, (84, 25, 48, 48)), (59, (84, 25, 48, 48)), (188, (83, 26, 48, 48)), (165, (68, 21, 48, 48))),
    "C": ((0, (42, 20, 43, 75)), (150, (39, 18, 40, 73)), (2, (42, 20, 43, 75)), (61, (39, 18, 40, 73))),
    "D": ((13, (62, 28, 52, 28)), (77, (60, 25, 49, 26)), (53, (62, 28, 52, 28)), (0, (54, 23, 47, 26))),
    "E": ((107, (90, 25, 45, 45)), (56, (90, 25, 45, 45)), (188, (89, 26, 45, 45)), (166, (74, 21, 45, 45))),
    "F": ((1, (74, 30, 38, 38)), (154, (74, 30, 33, 33)), (0, (74, 30, 38, 38)), (61, (74, 30, 33, 33))),
}
SAMPLE_HOURS = (8, 12, 18, 22)


@dataclass(frozen=True)
class Pattern:
    allowed: tuple[tuple[bool, ...], ...]

    def allows(self, direction, movement):
        return self.allowed[direction][movement]


def apportioned(total, weights):
    """Largest-remainder allocation, deterministic on ties."""
    denominator = sum(weights)
    quotas = [total * w / denominator for w in weights]
    counts = [floor(q) for q in quotas]
    order = sorted(range(len(quotas)), key=lambda i: counts[i] - quotas[i])
    for i in order[:total - sum(counts)]:
        counts[i] += 1
    return counts


def approach_names(node):
    if not isinstance(node.point, str):
        return list("ENWS")
    names = []
    for incoming, outgoing in zip(node.inward_edges, node.outward_edges):
        shape = outgoing.shape if outgoing else incoming.shape[::-1]
        (lat, lon), (lat2, lon2) = shape[:2]
        angle = degrees(atan2((lon2 - lon) * cos(radians(lat)), lat2 - lat))
        quarter = round(angle / 90)
        if abs(angle - quarter * 90) > 25:
            return []
        names.append("NESW"[quarter % 4])
    return names if len(set(names)) == len(names) else []


class JunctionPlan:
    def __init__(self, node, site):
        self.site = site
        arms = approach_names(node)
        self.cardinal = len(arms) == 4 and set(arms) == set("NESW")
        if self.cardinal:
            groups = [("NS", (1,)), ("NS", (0,))]
            groups += ([("E", (0, 1)), ("W", (0, 1))] if site in "BEF"
                       else [("EW", (1,)), ("EW", (0,))])
            groups = [(tuple(arms.index(a) for a in labels), turns) for labels, turns in groups]
        else:
            # Non-cardinal / multi-leg geometry: protect one approach at a time.
            groups = [((i,), (0, 1)) for i, edge in enumerate(node.inward_edges) if edge]
        group_for = {(arm, turn): i for i, (indices, turns) in enumerate(groups)
                          for arm in indices for turn in turns}
        self.patterns = tuple(Pattern(tuple(tuple(group_for.get((arm, turn)) == i for turn in range(3))
                                            for arm in range(len(node.inward_edges))))
                              for i in range(max(1, len(groups))))
        self.next_cycle = None
        self.boundaries = ()
        self.phases = ()

    def update(self, tick, clock, step):
        hour = int(clock // 3600) % 24
        night = 21 if self.site in "AD" else 22
        period = (bisect_right((6, 10, 17, night), hour) - 1) % 4
        offset, nominal = PROFILES[self.site][period]
        groups = len(self.patterns)
        minimum = ceil(MIN_GREEN_SECONDS / step)
        physical_cycle = max(round(sum(nominal) / step), next_green_tick(0, groups * minimum))
        cycle = green_index(physical_cycle)
        flexible = cycle - groups * minimum
        prior = ([seconds - MIN_GREEN_SECONDS - CHANGE_SECONDS for seconds in nominal]
                 if self.cardinal else [1] * groups)
        start = tick
        if self.next_cycle is None:
            elapsed = (clock - SAMPLE_HOURS[period] * 3600 - offset) % sum(nominal)
            start -= min(cycle - 1, green_index(int(elapsed / step)))
        allocations = apportioned(flexible, prior)
        lengths = [minimum + extra for extra in allocations]
        self.boundaries = tuple(accumulate(lengths, initial=start))[1:]
        self.phases = tuple(range(groups))
        self.next_cycle = self.boundaries[-1]


class BucheonControl:
    policy = POLICY

    def __init__(self, settings, step, nodes, sites):
        start = settings.get("start_time", "08:00")
        if not isinstance(start, str) or not re.fullmatch(r"(?:[01]\d|2[0-3]):[0-5]\d", start):
            raise ValueError("부천 신호 시작시각은 HH:MM 형식으로 입력하세요.")
        h, m = map(int, start.split(":"))
        self.start = h * 3600 + m * 60
        self.step = step
        ids = [n.point if isinstance(n.point, str) else f"{n.point[0]},{n.point[1]}" for n in nodes]
        default_grid = {f"{i//3},{i%3}": site for i, site in enumerate("ABCDEF")}
        if sites is None:
            sites = default_grid if set(ids) == set(default_grid) and all(isinstance(n.point, tuple) for n in nodes) else {}
        if not isinstance(sites, dict) or any(k not in ids or not isinstance(v, str) or v not in PROFILES
                                               for k, v in sites.items()):
            raise ValueError("bucheon_sites must map existing intersection IDs to A–F")
        self.plans = {n.point: JunctionPlan(n, sites.get(key, "C")) for n, key in zip(nodes, ids) if n.signalized}

    def patterns_at(self, node):
        return self.plans[node.point].patterns

    def phase_at(self, node, tick, choices=None):
        if is_all_red(tick):
            return 0
        plan = self.plans[node.point]
        green_tick = green_index(tick)
        if plan.next_cycle is None or green_tick >= plan.next_cycle:
            clock = (self.start + tick * self.step) % 86400
            plan.update(green_tick, clock, self.step)
        return plan.phases[bisect_right(plan.boundaries, green_tick)]
