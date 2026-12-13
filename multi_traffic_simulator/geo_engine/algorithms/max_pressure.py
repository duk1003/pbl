"""Rank signals by the difference between upstream and downstream queues."""
from math import ceil


def direction_priority(control, intersection, direction, queues, tick, infinite_edge_type):
    upstream = storage_pressure(intersection.inward_edges[direction], infinite_edge_type)
    downstream_pressures = {}
    score, count = 0.0, 0
    for vehicle in control.projected_crossings(intersection, direction, queues, tick):
        target = vehicle.next_edge
        if target not in downstream_pressures:
            downstream_pressures[target] = storage_pressure(target, infinite_edge_type)
        score += upstream - downstream_pressures[target]
        count += 1
    # A direction that can send traffic takes precedence over an idle direction.
    rotation = tick // len(control.block)
    tie_break = (direction - rotation) % len(intersection.inward_edges)
    return count == 0, -score, -count, tie_break, direction


def storage_pressure(edge, infinite_edge_type):
    occupancy = sum(len(lane.vehicles) for lane in edge.lanes)
    if isinstance(edge, infinite_edge_type):
        # Map an unbounded entry queue to [0, 1). Exit edges have no queue.
        return occupancy / (occupancy + 1)
    lane_capacity = sum(ceil(lane.vehicle_capacity) for lane in edge.lanes)
    pressure = occupancy / lane_capacity if lane_capacity else 1.0
    road = edge.road_capacity
    if road is not None:
        road_pressure = sum(len(lane.vehicles) for lane in road.lanes) / road.limit
        pressure = max(pressure, road_pressure)
    return pressure
