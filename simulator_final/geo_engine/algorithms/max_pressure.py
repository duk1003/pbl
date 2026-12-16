"""Rank signals by the difference between upstream and downstream queues."""
from math import ceil


def direction_priority(control, intersection, direction, queues, tick, infinite_edge_type, oldest_waiting):
    upstream = storage_pressure(intersection.inward_edges[direction], infinite_edge_type)
    downstream_pressures = {}
    score, count = 0.0, 0
    oldest_overdue = (float("inf"), float("inf"))
    for vehicle in control.projected_crossings(intersection, direction, queues, tick):
        target = vehicle.next_edge
        if target not in downstream_pressures:
            downstream_pressures[target] = storage_pressure(target, infinite_edge_type)
        difference = upstream - downstream_pressures[target]
        score += difference if control.starvation_steps is None else max(0.0, difference)
        count += 1
        if control.starvation_steps is not None and tick - vehicle.waiting_since >= control.starvation_steps:
            oldest_overdue = min(oldest_overdue, (vehicle.waiting_since, vehicle.input_order))
    if control.starvation_steps is None:
        rotation = tick // len(control.block)
        tie_break = (direction - rotation) % len(intersection.inward_edges)
        return count == 0, -score, -count, tie_break, direction
    # With no projected discharge, use queue age so a short blockage does not choose an empty approach.
    return oldest_overdue, -score, -count, oldest_waiting, direction


def storage_pressure(edge, infinite_edge_type):
    edge = edge.whole_road
    occupancy = sum(len(lane.vehicles) for lane in edge.lanes)
    if edge.entry_storage:
        return min(1.0, occupancy / edge.entry_storage)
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


def grid_pressure(queues, finite_edge_type):
    score = 0
    for _, queue in queues:
        target = queue[0].next_edge
        downstream = 0
        if isinstance(target, finite_edge_type):
            downstream = sum(len(lane.vehicles) for lane in target.lanes)
        score += max(0, len(queue) - downstream)
    return score
