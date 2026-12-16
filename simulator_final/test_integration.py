import json
import threading
import unittest
from collections import defaultdict
from fractions import Fraction
from math import ceil
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from serve import ALL_POLICIES, Handler, ROOT, Server, compare_for_web, simulate_for_web
from geo_engine.algorithms import ADVANCED_POLICIES, FULL_PHASE_DP_POLICIES
from geo_engine.algorithms import dp_greedy, mpc
from geo_engine.simulator import load_scenario


PLANNED_POLICIES = {*FULL_PHASE_DP_POLICIES, *ADVANCED_POLICIES} - {"webster"}


class FinalSimulatorTests(unittest.TestCase):
    def setUp(self):
        self.catalog = json.loads((ROOT / "test_inputs/index.json").read_bytes())

    def scenario(self, case):
        return json.loads((ROOT / f"test_inputs/{case}.json").read_bytes())

    def test_all_policies_share_the_input_and_report_metrics(self):
        scenario = self.scenario("arterial__minimal")
        result = compare_for_web(scenario, 48, policies=ALL_POLICIES)
        self.assertEqual(tuple(result), ALL_POLICIES)
        for policy, metrics in result.items():
            with self.subTest(policy=policy):
                self.assertEqual(metrics["total"], 2, metrics)
                self.assertIn("evaluation", metrics)
                self.assertIn("signal_ms", metrics)
                self.assertEqual(metrics["scheduled_all_red_steps"], 7 if policy in PLANNED_POLICIES else 12)

    def test_road_models_and_input_files_can_be_replayed(self):
        self.assertEqual(len(self.catalog), 99)
        demand_by_case = defaultdict(dict)
        for entry in self.catalog:
            with self.subTest(case=entry["id"]):
                data = simulate_for_web(self.scenario(entry["id"]), 1)
                self.assertEqual(data["summary"]["total"], entry["vehicles"])
                demand_by_case[entry["scenario_id"]][entry["demand_level"]] = entry["vehicles"]
        self.assertEqual(len(demand_by_case), 33)
        demand_by_profile = defaultdict(list)
        for case, levels in demand_by_case.items():
            low, medium, high = (levels[level] for level in ("low", "medium", "high"))
            self.assertLess(low, medium)
            self.assertLess(medium, high)
            demand_by_profile[case.split("__", 1)[1]].append((low, medium, high))
        self.assertEqual(len(demand_by_profile), 11)
        for counts in demand_by_profile.values():
            self.assertEqual(counts, [counts[0]] * 3)
        with (ROOT / "map_road_importer/extracted/bucheon_map.json").open(encoding="utf-8") as source:
            scenario = json.load(source)
        for policy in ("bucheon_tod", "webster", "mpc_max_pressure"):
            with self.subTest(policy=policy):
                data = simulate_for_web({**scenario, "control": {"policy": policy}}, 2)
                self.assertIn("geometry", data)
                self.assertEqual(len(data["frames"]), 2)

    def test_grid_travel_time_in_both_signal_schemes(self):
        scenario = {"rows": 1, "cols": 2, "travel_steps": 5, "vehicles": [
            {"id": "trip", "start": "W0", "destination": "E0", "path": ["0,0->0,1"], "spawn_time": 0}]}
        for control in ({"policy": "greedy", "durations": [1, 1, 1, 1]},
                        {"policy": "greedy", "pattern": "algorithm_only"}):
            with self.subTest(control=control):
                result = simulate_for_web({**scenario, "control": control}, 20)
                self.assertEqual(result["summary"]["arrival_times"]["trip"], 6)
                self.assertEqual(result["summary"]["mean_delay"], 0)

    def test_full_left_turn_pocket_blocks_one_upstream_lane(self):
        path = ROOT / "map_road_importer/extracted/left_turn_pocket_example.json"
        scenario = json.loads(path.read_bytes())
        result = simulate_for_web(scenario, scenario["max_steps"])
        frames = result["frames"]
        self.assertEqual(result["geometry"]["edge_lane_counts"]["A:forward"], 1)
        self.assertEqual(result["geometry"]["edge_lane_counts"]["B:forward"], 2)
        self.assertEqual(result["patterns"]["M"], [])
        first_entries = [v for frame in frames[:23] for v, edge in frame["moved"] if edge == "B:forward"]
        self.assertEqual(first_entries, ["V01", "V02", "V03", "V04", "V05"])
        self.assertIn(("V06", "B:forward"), frames[25]["blocked"])
        self.assertIn(("M", 0, 0, ["V06", "V07", "V08"]), frames[25]["queues"])
        self.assertIn(("V06", "B:forward"), frames[41]["moved"])
        self.assertIn(("V07", "B:forward"), frames[42]["moved"])
        self.assertIn(("V08", "B:forward"), frames[43]["moved"])
        self.assertEqual(result["summary"]["arrived"], 8)
        metrics = compare_for_web(scenario, scenario["max_steps"], policies=["mpc_greedy"])["mpc_greedy"]
        self.assertEqual(set(metrics["evaluation"]["throughput_by_intersection"]), {"1", "2"})

    def test_busy_left_turn_pocket_blocks_only_its_upstream_lane(self):
        path = ROOT / "map_road_importer/extracted/left_turn_pocket_busy_example.json"
        scenario = json.loads(path.read_bytes())
        result = simulate_for_web(scenario, scenario["max_steps"])
        frames = result["frames"]
        self.assertEqual(result["geometry"]["edge_lane_counts"]["A:forward"], 2)
        self.assertEqual(result["geometry"]["edge_lane_counts"]["B:forward"], 3)
        frame = frames[29]
        self.assertIn(("2", 0, 0, ["V01", "V02", "V03", "V04", "V05"]), frame["queues"])
        self.assertEqual(frame["blocked"], [("V06", "B:forward")])
        queue = next(queue for point, _, lane, queue in frame["queues"] if point == "M" and lane == 1)
        self.assertEqual((queue[0], queue[1], len(queue)), ("V06", "V08", 9))
        self.assertIn(("V21", "B:forward"), frame["moved"])
        self.assertFalse(any(vehicle in queue for vehicle, _ in frame["moved"]))
        self.assertIn(("V06", "B:forward"), frames[41]["moved"])
        self.assertIn(("V08", "B:forward"), frames[42]["moved"])
        self.assertEqual(result["summary"]["arrived"], 40)
        self.assertEqual(sum(v["destination"] == "north" for v in scenario["vehicles"]), 14)
        self.assertEqual(frame["spillback"], {"blocked": ["V06"], "followers": 8, "other_lane_passes": 1})
        self.assertEqual(result["summary"]["spillback"]["single_lane_step"], 30)
        self.assertEqual(result["summary"]["spillback"]["blocked_seconds"], 23)

    def test_busy_pocket_comparison_replays_the_same_input_over_http(self):
        with Server(("127.0.0.1", 0), Handler) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            root = f"http://127.0.0.1:{server.server_port}"
            try:
                with urlopen(root + "/api/road-networks/left_turn_pocket_busy_example.json", timeout=5) as response:
                    scenario = json.load(response)

                def post(path, options):
                    payload = {"scenario": scenario, "max_steps": scenario["max_steps"], "options": options}
                    with urlopen(Request(root + path, data=json.dumps(payload).encode()), timeout=5) as response:
                        return json.load(response)

                policies = ["preset", "mpc_greedy", "dp_full_phases", "dp_greedy_full_phases", "bucheon_tod"]
                results = post("/api/compare", {"policies": policies})
                expected_blocked = [23, 3, 3, 3, 2]
                expected_ids = {vehicle["id"] for vehicle in scenario["vehicles"]}
                for policy, blocked in zip(policies, expected_blocked):
                    with self.subTest(policy=policy):
                        replay = post("/api/simulate", {"policy": policy})
                        summary = replay["summary"]
                        self.assertEqual(set(summary["arrival_times"]), expected_ids)
                        self.assertEqual(summary["arrival_times"], results[policy]["arrival_times"])
                        self.assertEqual(summary["spillback"], results[policy]["spillback"])
                        self.assertEqual(summary["spillback"]["blocked_seconds"], blocked)
                        self.assertEqual(replay["geometry"]["edge_lane_counts"]["B:forward"], 3)
            finally:
                server.shutdown()

    def test_max_pressure_example_retains_its_downstream_capacity_effect(self):
        scenario = json.loads((ROOT / "max_pressure_example.json").read_bytes())
        result = compare_for_web(scenario, 40, policies=["greedy", "max_pressure"])
        self.assertEqual(result["greedy"]["arrived"], 12)
        self.assertEqual(result["max_pressure"]["arrived"], 12)
        self.assertLess(result["max_pressure"]["mean_travel_time"], result["greedy"]["mean_travel_time"])

    def test_greedy_prefers_the_higher_rate_even_with_fewer_crossings(self):
        demand = [(f"north-{i}", "N0", "S0") for i in range(4)]
        demand += [("east", "E0", "W0"), ("west", "W0", "E0")]
        scenario = {"rows": 1, "cols": 1, "time_step": 2,
                    "control": {"policy": "greedy", "durations": [4, 1, 1, 1]},
                    "vehicles": [{"id": name, "start": start, "destination": end, "path": [], "spawn_time": 0}
                                 for name, start, end in demand]}
        result = simulate_for_web(scenario, 1)
        first = result["frames"][0]
        # North-south can serve 4 in 8 seconds; east-west can serve 2 in 2 seconds.
        self.assertEqual(first["phases"]["0,0"], 1)
        self.assertEqual(set(first["arrived"]), {"east", "west"})

    def test_all_mpc_modes_can_release_opposing_straight_traffic_together(self):
        scenario = {"rows": 1, "cols": 1, "vehicles": [
            {"id": "east", "start": "E0", "destination": "W0", "path": [], "spawn_time": 0},
            {"id": "west", "start": "W0", "destination": "E0", "path": [], "spawn_time": 0},
        ]}
        candidate_phases = mpc.SignalPrograms.candidate_phases
        for policy in ("mpc_all", "mpc_greedy", "mpc_max_pressure"):
            with self.subTest(policy=policy):
                rankings = []

                def record(programs, node, tick):
                    ranked = candidate_phases(programs, node, tick)
                    rankings.append((tick, ranked))
                    return ranked

                control = {"policy": policy, "green_steps": 1, "horizon": 2}
                with patch.object(mpc.SignalPrograms, "candidate_phases", record):
                    output = simulate_for_web({**scenario, "control": control}, 1)
                tick, ranked = rankings[0]
                self.assertEqual(tick, 0)
                self.assertEqual(ranked[0], 1)
                self.assertEqual(set(ranked), set(range(16)))
                self.assertEqual({tick for tick, _ in rankings[1:]}, {29})
                frame = output["frames"][0]
                phases = output["patterns"]["0,0"]
                self.assertEqual(len(phases), 17)  # 16 green options and clearance.
                self.assertEqual(set(frame["arrived"]), {"east", "west"})
                self.assertEqual(phases[frame["phases"]["0,0"]], (
                    (False, True, False), (False, False, False),
                    (False, True, False), (False, False, False),
                ))

    def test_planned_policies_hold_green_for_22_seconds_before_clearance(self):
        scenario = {"rows": 1, "cols": 1, "vehicles": [
            {"id": "east", "start": "E0", "destination": "W0", "path": [], "spawn_time": 0},
            {"id": "north", "start": "N0", "destination": "S0", "path": [], "spawn_time": 22},
        ]}
        for policy in ("mpc_greedy", *FULL_PHASE_DP_POLICIES):
            for step_seconds in (1, 2.5, .1):
                with self.subTest(policy=policy, step_seconds=step_seconds):
                    green_steps = ceil(22 / Fraction(str(step_seconds)))
                    clearing_steps = green_steps // 3
                    control = {"policy": policy, "green_steps": 3}
                    output = simulate_for_web({**scenario, "control": control, "time_step": step_seconds},
                                              green_steps + clearing_steps + 1)
                    frames = output["frames"]
                    self.assertEqual([frame["phases"]["0,0"] for frame in frames],
                                     [1] * green_steps + [16] * clearing_steps + [0])
                    self.assertFalse(any(f["arrived"] for f in frames[green_steps:-1]))
                    self.assertEqual(frames[-1]["arrived"], ["north"])

    def test_full_phase_dp_tries_all_bucheon_phases_and_serves_opposing_traffic(self):
        policy = {"policy": "dp_full_phases"}
        map_data = json.loads((ROOT / "map_road_importer/extracted/bucheon_map.json").read_bytes())
        sim = load_scenario({**map_data, "control": policy})
        combinations = list(sim.planner.actions())
        self.assertEqual(len(sim.planner.nodes), 6)
        for node in sim.planner.nodes:
            self.assertEqual(sim.control.patterns_at(node), mpc.SignalPrograms.node_patterns(node))
            self.assertEqual({action[node.point] for action in combinations}, set(range(16)))

        scenario = {"rows": 1, "cols": 1, "control": policy, "vehicles": [
            {"id": "west", "start": "W0", "destination": "E0", "path": [], "spawn_time": 0},
            {"id": "east", "start": "E0", "destination": "W0", "path": [], "spawn_time": 0},
        ]}
        result = simulate_for_web(scenario, 1)
        self.assertEqual(len(result["patterns"]["0,0"]), 17)
        self.assertEqual(set(result["frames"][0]["arrived"]), {"east", "west"})

    def test_full_phase_hybrid_groups_only_actions_with_equal_block_outcomes(self):
        scenario = {"rows": 1, "cols": 1, "control": {"policy": "dp_greedy_full_phases"},
                    "vehicles": [
                        {"id": "west", "start": "W0", "destination": "E0", "path": [], "spawn_time": 0},
                        {"id": "east", "start": "E0", "destination": "W0", "path": [], "spawn_time": 1},
                        {"id": "north", "start": "N0", "destination": "S0", "path": [], "spawn_time": 2},
                    ]}
        sim = load_scenario(scenario)
        planner = sim.planner
        sim.release_vehicles()
        initial = planner.save()
        end = planner.decision_tick(sim.tick)
        all_actions = list(dp_greedy.actions(sim, planner.nodes, planner.span, planner.ranked_phases))
        unique_actions = list(planner.actions())
        self.assertEqual(len(all_actions), 16)
        self.assertLess(len(unique_actions), len(all_actions))

        def outcomes(actions):
            results = set()
            for action in actions:
                planner.restore(initial)
                delay = planner.advance(action, end)
                arrivals = tuple((v.id, v.arrived_at) for v in sim.arrivals)
                results.add((delay, arrivals, planner.key()))
            return results

        self.assertEqual(outcomes(unique_actions), outcomes(all_actions))

    def test_policy_clearance_ticks_stop_right_turns(self):
        scenario = {"rows": 1, "cols": 1}
        controls = [{"policy": policy, "pattern": "combined_only", "first": 2, "green_steps": 2}
                    for policy in ALL_POLICIES]
        controls += [{"policy": policy, "durations": [1] * 4}
                     for policy in ("fifo", "greedy", "round_robin", "max_pressure",
                                    "dp_approx", "dp_exact", "dp_greedy")]
        for control in controls:
            with self.subTest(control=control):
                planned = control["policy"] in PLANNED_POLICIES
                red_times = [*range(22, 29), *range(51, 58), *range(80, 88)] if planned else [3, 7]
                horizon = 89 if planned else 12
                spawns = (22, 51, 80) if planned else (3, 7)
                demand = [{"id": str(tick), "start": "N0", "destination": "W0", "path": [], "spawn_time": tick}
                          for tick in spawns]
                result = simulate_for_web({**scenario, "control": control, "vehicles": demand}, horizon)
                red_frames = [frame for frame in result["frames"] if frame["forced_all_red"]]
                self.assertEqual([frame["time"] for frame in red_frames], red_times)
                for frame in red_frames:
                    self.assertFalse(frame["moved"])
                    mask = result["patterns"]["0,0"][frame["phases"]["0,0"]]
                    self.assertFalse(any(any(arm) for arm in mask))
                self.assertEqual(result["summary"]["scheduled_all_red_steps"], 22 if planned else 3)

    def test_mpc_uses_beam_search_for_small_networks_and_tries_each_junctions_phases(self):
        visited = []
        candidates = [tuple(range(8)), tuple(range(8)), tuple(range(8))]

        def score(plan):
            visited.append(plan)
            return sum(7 - phase for phase in plan)

        self.assertEqual(mpc.choose_joint_phases(candidates, score), (7, 7, 7))
        self.assertLessEqual(len(visited), 8 + 2 * mpc.JOINT_BEAM_WIDTH * 8)
        for index, phases in enumerate(candidates):
            self.assertEqual({plan[index] for plan in visited}, set(phases))

    def test_catalog_and_selected_comparison_over_http(self):
        with Server(("127.0.0.1", 0), Handler) as server:
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            root = f"http://127.0.0.1:{server.server_port}"
            try:
                with urlopen(root + "/api/test-inputs", timeout=5) as response:
                    self.assertEqual(len(json.load(response)), 99)
                with urlopen(root + "/api/bucheon-samples", timeout=5) as response:
                    samples = json.load(response)
                self.assertEqual([entry["vehicles"] for entry in samples], [80, 223, 229])
                for entry in samples:
                    with urlopen(root + "/api/bucheon-samples/" + entry["id"], timeout=5) as response:
                        self.assertEqual(len(json.load(response)["vehicles"]), entry["vehicles"])
                with urlopen(root + "/api/test-inputs/complex__minimal", timeout=5) as response:
                    scenario = json.load(response)
                self.assertEqual(scenario["test_case"]["id"], "complex__minimal")
                payload = {"scenario": scenario, "max_steps": 8, "options": {"policies": ["webster", "dp_approx"]}}
                with urlopen(Request(root + "/api/compare", data=json.dumps(payload).encode()), timeout=5) as response:
                    self.assertEqual(list(json.load(response)), ["webster", "dp_approx"])
                with self.assertRaises(HTTPError) as error:
                    urlopen(root + "/api/test-inputs/not-in-catalog", timeout=5)
                self.assertEqual(error.exception.code, 404)
                error.exception.close()
            finally:
                server.shutdown()
                thread.join()
