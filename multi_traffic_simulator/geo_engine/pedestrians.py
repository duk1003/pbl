"""Synthetic crosswalk occupancy shared by the two simulation engines."""

from math import ceil


class PedestrianCrossings:
    def __init__(self, intersections, time_step, enabled):
        if type(enabled) is not bool:
            raise ValueError("pedestrians must be true or false")
        self.enabled = enabled
        self.interval = max(2, ceil(12 / time_step))
        self.duration = min(self.interval - 1, ceil(5 / time_step))
        self.arms = []
        if enabled:
            for intersection in intersections:
                if not getattr(intersection, "signalized", True):
                    continue
                arms = tuple(slot for slot, (incoming, outgoing) in enumerate(
                    zip(intersection.inward_edges, intersection.outward_edges))
                    if incoming is not None or outgoing is not None)
                if arms:
                    self.arms.append((intersection.point, arms))

    def active(self, tick):
        active = {}
        for offset, (point, arms) in enumerate(self.arms):
            interval, elapsed = divmod(tick + offset, self.interval)
            if elapsed < self.duration:
                active[point] = arms[interval % len(arms)]
        return active
