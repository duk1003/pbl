"""Traffic measurements for comparing signal policies."""

from dataclasses import dataclass
from fractions import Fraction
from math import ceil


@dataclass(frozen=True)
class Measures:
    waits: tuple
    stopped: frozenset
    stops: int
    approach_waits: tuple
    queue_totals: tuple
    queue_peaks: tuple
    crossings: tuple


class Evaluation:
    def __init__(self, simulator, max_steps):
        self.vehicles = {v.id: v for _, v in simulator.pending}
        self.vehicle_count = len(self.vehicles)
        self.time_step = simulator.time_step
        junctions = [node for node in simulator.intersections if getattr(node, "fork_of", None) is None]
        self.points = {node.point: i for i, node in enumerate(junctions)}
        self.approaches = [(node.point, side) for node in junctions
                           for side, edge in enumerate(node.inward_edges) if edge is not None]
        indices = {approach: i for i, approach in enumerate(self.approaches)}
        # Cars waiting where a road widens belong to the approach they are queueing for.
        self.lanes = [(indices[getattr(node, "fork_of", None) or (node.point, side)], lane) for node in simulator.intersections
                      for side, edge in enumerate(node.inward_edges) if edge is not None for lane in edge.lanes]
        demand = [0] * len(self.approaches)
        for vehicle in self.vehicles.values():
            for segment in vehicle.route:
                if segment.intersection in self.points:
                    demand[indices[segment.intersection, segment.source]] += 1
        self.demand = tuple(demand)
        last_release = max((ceil(t / self.time_step) for t, _ in simulator.pending), default=0)
        longest_route = max((v.free_travel_ticks if simulator.geographic else v.grid_free_travel_ticks
                             for v in self.vehicles.values()), default=1)
        self.window = max(1, min(max_steps, last_release + longest_route))

    def initial(self):
        empty = (0,) * len(self.approaches)
        return Measures((0,) * self.vehicle_count, frozenset(), 0, empty, empty, empty, (0,) * len(self.points))

    def record(self, measures, event, tick):
        moved = {vehicle_id for vehicle_id, _ in event["moved"]}
        waits = list(measures.waits)
        stopped = set()
        waiting_by_approach = [0] * len(self.approaches)
        for approach, lane in self.lanes:
            for vehicle in lane.vehicles:
                if vehicle.id not in moved and vehicle.queued_since <= tick:
                    waits[vehicle.input_order] += 1
                    stopped.add(vehicle.input_order)
                    waiting_by_approach[approach] += 1
        approach_waits = tuple(a + b for a, b in zip(measures.approach_waits, waiting_by_approach))
        totals, peaks, crossings = measures.queue_totals, measures.queue_peaks, measures.crossings
        if tick < self.window:
            totals = tuple(a + b for a, b in zip(totals, waiting_by_approach))
            peaks = tuple(map(max, zip(peaks, waiting_by_approach)))
            counts = list(crossings)
            for vehicle_id in moved:
                vehicle = self.vehicles[vehicle_id]
                point = vehicle.route[vehicle.progression - 1].intersection
                if point in self.points:
                    counts[self.points[point]] += 1
            crossings = tuple(counts)
        return Measures(tuple(waits), frozenset(stopped), measures.stops + len(stopped - measures.stopped),
                        approach_waits, totals, peaks, crossings)

    def wait_statistics(self, measures):
        waits = sorted(measures.waits)
        return (waits[(95 * len(waits) + 99) // 100 - 1], waits[-1]) if waits else (0, 0)

    def direction_delays(self, measures):
        return tuple(Fraction(wait, demand) if demand else Fraction(0)
                     for wait, demand in zip(measures.approach_waits, self.demand))

    def report(self, measures):
        p95, longest = self.wait_statistics(measures)
        delays = self.direction_delays(measures)
        directions = {}
        for i, (point, side) in enumerate(self.approaches):
            label = f"{point}:{side + 1}" if isinstance(point, str) else f"{point[0]},{point[1]}:{'ENWS'[side]}"
            directions[label] = {
                "mean_delay": float(delays[i] * self.time_step) if self.demand[i] else None,
                "mean_queue": measures.queue_totals[i] / self.window,
                "max_queue": measures.queue_peaks[i],
            }
        return {
            "window_steps": self.window,
            "mean_wait": float(Fraction(sum(measures.waits), self.vehicle_count) * self.time_step)
                         if self.vehicle_count else None,
            "wait_p95": float(p95 * self.time_step),
            "max_wait": float(longest * self.time_step),
            "worst_direction_delay": float(max(delays, default=0) * self.time_step),
            "mean_stops": measures.stops / self.vehicle_count if self.vehicle_count else None,
            "throughput": sum(measures.crossings),
            "throughput_by_intersection": {point if isinstance(point, str) else f"{point[0]},{point[1]}":
                                           measures.crossings[i] for point, i in self.points.items()},
            "mean_queue": sum(measures.queue_totals) / self.window,
            "max_approach_queue": max(measures.queue_peaks, default=0),
            "directions": directions,
        }
