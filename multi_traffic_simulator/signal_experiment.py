"""Compare four signal-control policies on a full 2x3 grid.

Run python signal_experiment.py --help for options. All policies use the
geographic engine's grid movement rules and the same scenario.
"""

import argparse
import json
from pathlib import Path
from time import perf_counter

if __package__:
    from .geo_engine.algorithms.mpc import (
        MPC_CANDIDATE_MODES, RolloutSignals, SignalPrograms, centralized_mpc, traffic_cost,
    )
    from .geo_engine.algorithms.webster import webster_programs
    from .geo_engine.simulator import load_scenario
else:
    from geo_engine.algorithms.mpc import (
        MPC_CANDIDATE_MODES, RolloutSignals, SignalPrograms, centralized_mpc, traffic_cost,
    )
    from geo_engine.algorithms.webster import webster_programs
    from geo_engine.simulator import load_scenario


POLICIES = ("fixed", "greedy", "max_pressure", "mpc")
GRID = {(row, col) for row in range(2) for col in range(3)}


class ExperimentControl(RolloutSignals):
    def __init__(self, sim, programs, policy, horizon, fixed=None, *, mpc_candidates="max_pressure"):
        super().__init__(programs, sim.intersections)
        self.sim = sim
        self.policy = policy
        self.horizon = horizon
        self.fixed = fixed
        self.mpc_candidates = mpc_candidates
        self.last_decision = -1
        self.decision_times = []

    def phase_at(self, node, tick):
        if self.fixed is not None:
            program = self.fixed[node.point]
            return program[tick % len(program)]
        if tick % self.programs.block_steps == 0 and tick != self.last_decision:
            # The engine has already released the vehicles due at this tick.
            started = perf_counter()
            if self.policy == "mpc":
                self.directions = centralized_mpc(self.sim, self.programs, self.horizon,
                                                  self.directions or None, self.mpc_candidates)
            else:
                self.directions = self.programs.baseline(self.sim, self.policy)
            self.last_decision = tick
            self.decision_times.append(perf_counter() - started)
        return super().phase_at(node, tick)


def run_policy(scenario, policy, options, *, mpc_candidates="max_pressure"):
    data = {key: value for key, value in scenario.items() if key != "control"}
    sim = load_scenario(data)
    if sim.geographic or "roads" in data or {node.point for node in sim.intersections} != GRID:
        raise ValueError("This experiment requires a full 2x3 grid.")
    programs = SignalPrograms(options.green_steps)
    fixed = None
    if policy == "fixed":
        fixed = webster_programs(sim, options.green_steps, options.design_seconds, options.max_cycle_seconds)
    control = ExperimentControl(sim, programs, policy, options.horizon, fixed,
                                mpc_candidates=mpc_candidates)
    sim.control = control
    waiting = saturated = 0

    def collect(event):
        nonlocal waiting, saturated
        step_wait, step_full = traffic_cost(sim, event)
        waiting += step_wait
        saturated += step_full

    summary = sim.run(options.max_steps, on_step=collect, evaluate=True)
    times = control.decision_times
    return {
        "arrived": summary["arrived"],
        "unfinished": summary["total"] - summary["arrived"],
        "steps": summary["steps"],
        "mean_travel_seconds": summary["mean_travel_time"],
        "total_wait_vehicle_seconds": float(waiting * sim.time_step),
        "p95_wait_seconds": summary["evaluation"]["wait_p95"],
        "link_full_lane_seconds": float(saturated * sim.time_step),
        "mean_decision_ms": 1000 * sum(times) / len(times) if times else None,
        **({"fixed_cycle_seconds": {f"{row},{col}": float(len(phases) * sim.time_step)
                                    for (row, col), phases in fixed.items()}} if fixed is not None else {}),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, default=Path(__file__).with_name("scenario.json"))
    parser.add_argument("--policy", choices=(*POLICIES, "all"), default="all")
    parser.add_argument("--mpc-candidates", choices=(*MPC_CANDIDATE_MODES, "compare"), default="max_pressure",
                        help="First-block MPC candidates (compare runs all three modes)")
    parser.add_argument("--max-steps", type=int, default=240)
    parser.add_argument("--green-steps", type=int, default=3)
    parser.add_argument("--horizon", type=int, choices=range(1, 5), default=2, help="Prediction blocks")
    parser.add_argument("--design-seconds", type=float, default=60,
                        help="Design interval represented by the routes for the fixed-time baseline")
    parser.add_argument("--max-cycle-seconds", type=float, default=60,
                        help="Fixed-time cycle cap, subject to minimum green and clearance")
    options = parser.parse_args()
    if not (1 <= options.green_steps <= 60 and options.max_steps > 0
            and 0 < options.design_seconds < float("inf") and 0 < options.max_cycle_seconds < float("inf")):
        parser.error("Use positive finite timing values and 1 to 60 green steps.")
    try:
        scenario = json.loads(options.scenario.read_text(encoding="utf-8"))
        policies = POLICIES if options.policy == "all" else (options.policy,)
        results = {}
        for policy in policies:
            if policy == "mpc" and options.mpc_candidates == "compare":
                for mode in MPC_CANDIDATE_MODES:
                    results[f"mpc_{mode}"] = run_policy(scenario, policy, options, mpc_candidates=mode)
            else:
                results[policy] = run_policy(scenario, policy, options, mpc_candidates=options.mpc_candidates)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
