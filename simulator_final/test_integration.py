import json
import threading
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from serve import ALL_POLICIES, Handler, ROOT, Server, compare_for_web, simulate_for_web
from geo_engine.algorithms import mpc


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
                self.assertEqual(metrics["scheduled_all_red_steps"], 12)

    def test_road_models_and_input_files_can_be_replayed(self):
        self.assertEqual(len(self.catalog), 36)
        for entry in self.catalog:
            with self.subTest(case=entry["id"]):
                data = simulate_for_web(self.scenario(entry["id"]), 1)
                self.assertEqual(data["summary"]["total"], entry["vehicles"])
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
                self.assertEqual({tick for tick, _ in rankings[1:]}, {1})
                frame = output["frames"][0]
                phases = output["patterns"]["0,0"]
                self.assertEqual(len(phases), 17)  # 16 green options and clearance.
                self.assertEqual(set(frame["arrived"]), {"east", "west"})
                self.assertEqual(phases[frame["phases"]["0,0"]], (
                    (False, True, False), (False, False, False),
                    (False, True, False), (False, False, False),
                ))

    def test_mpc_keeps_one_clearance_step_between_green_phases(self):
        scenario = {"rows": 1, "cols": 1, "control": {"policy": "mpc_greedy"}, "vehicles": [
            {"id": "east", "start": "E0", "destination": "W0", "path": [], "spawn_time": 0},
            {"id": "north", "start": "N0", "destination": "S0", "path": [], "spawn_time": 3},
        ]}
        output = simulate_for_web(scenario, 5)
        frames = output["frames"]
        self.assertEqual([frame["phases"]["0,0"] for frame in frames], [1, 1, 1, 16, 0])
        self.assertFalse(frames[3]["arrived"])
        self.assertEqual(frames[4]["arrived"], ["north"])

    def test_all_policies_use_the_same_clearance_ticks_and_stop_right_turns(self):
        scenario = {"rows": 1, "cols": 1, "vehicles": [
            {"id": f"right-{tick}", "start": "N0", "destination": "W0", "path": [], "spawn_time": tick}
            for tick in (3, 7)
        ]}
        controls = [{"policy": policy, "pattern": "combined_only", "first": 2, "green_steps": 2}
                    for policy in ALL_POLICIES]
        controls += [{"policy": policy, "durations": [1] * 4}
                     for policy in ("fifo", "greedy", "round_robin", "max_pressure",
                                    "dp_approx", "dp_exact", "dp_greedy")]
        for control in controls:
            with self.subTest(control=control):
                result = simulate_for_web({**scenario, "control": control}, 12)
                red_frames = [frame for frame in result["frames"] if frame["forced_all_red"]]
                self.assertEqual([frame["time"] for frame in red_frames], [3, 7])
                for frame in red_frames:
                    self.assertFalse(frame["moved"])
                    mask = result["patterns"]["0,0"][frame["phases"]["0,0"]]
                    self.assertFalse(any(any(arm) for arm in mask))
                self.assertEqual(result["summary"]["scheduled_all_red_steps"], 3)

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
                    self.assertEqual(len(json.load(response)), 36)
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
