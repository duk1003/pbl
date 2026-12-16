"""Signal selection policies for the grid and road-network engines."""

# Keep the earlier MPC identifiers accepted by saved scenarios and API callers.
ADVANCED_POLICIES = ("webster", "mpc_greedy", "mpc_all", "mpc_max_pressure")
FULL_PHASE_DP_POLICY = "dp_full_phases"
FULL_PHASE_HYBRID_POLICY = "dp_greedy_full_phases"
FULL_PHASE_DP_POLICIES = (FULL_PHASE_DP_POLICY, FULL_PHASE_HYBRID_POLICY)
