"""Compatibility imports for the network DP planner."""

if __package__:
    from .algorithms.dp_exact import PlanningError
    from .algorithms.network_dp import NetworkDP
else:
    from algorithms.dp_exact import PlanningError
    from algorithms.network_dp import NetworkDP


__all__ = ["NetworkDP", "PlanningError"]
