"""Repeat a fixed order of phases or approach directions."""


def choose_in_order(order, block):
    return order[block % len(order)] if order else 0


def choose_direction(intersection, block, fixed_order):
    if isinstance(intersection.point, str):
        directions = [i for i, edge in enumerate(intersection.inward_edges) if edge is not None]
        return choose_in_order(directions, block)
    return choose_in_order(fixed_order, block)
