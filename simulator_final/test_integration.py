import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from geo_engine.midblock import feeders
from geo_engine.simulator import Pattern, storage_pressure
from serve import (ALL_POLICIES, Handler, ROOT, Server, compare_for_web, current, load_scenario, simulate_for_web,
                   uses_current_engine)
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

    def test_lane_headway_spaces_departures_in_both_engines(self):
        base = {"rows": 1, "cols": 1, "vehicles": [
            {"id": str(i), "start": "W0", "destination": "E0", "path": [], "spawn_time": 0} for i in range(4)]}
        signals = {"patterns": [[[True] * 3 for _ in range(4)]], "durations": [1]}
        # Steps 3, 7 and 11 are all red; a car held there leaves at the next green step.
        for seconds, expected in ((1, [0, 1, 2, 4]), (1.5, [0, 2, 4, 6]), (2, [0, 2, 4, 6]), (None, [0, 2, 4, 6]),
                                  (3, [0, 4, 8, 12])):
            scenario = {**base, "signals": signals, **({} if seconds is None else {"discharge_seconds": seconds})}
            for engine in ({}, {"edge_lanes": {"W0:in": ["S"]}}):
                with self.subTest(seconds=seconds, engine=engine):
                    result = simulate_for_web({**scenario, **engine}, 20)
                    self.assertEqual(sorted(result["summary"]["arrival_times"].values()), expected)
        for seconds in (0, -1, 61, "2"):
            with self.subTest(seconds=seconds), self.assertRaises(ValueError):
                simulate_for_web({**base, "signals": signals, "discharge_seconds": seconds}, 1)

    def test_planning_restores_the_headway_of_every_lane(self):
        scenario = self.scenario("bucheon_2x3__balanced")
        for control in ({"policy": "mpc_greedy"}, {"policy": "dp_approx", "durations": [2] * 4},
                        {"policy": "dp_approx", "pattern": "combined_only", "first": 3}):
            with self.subTest(control=control):
                entry = {**scenario, "control": control}
                sim = (current.load_scenario if uses_current_engine(entry) else load_scenario)(entry)
                lanes = [lane for node in sim.intersections for edge in node.inward_edges for lane in edge.lanes]
                last = {}
                for tick in range(60):
                    queued = {lane: lane.vehicles[0] for lane in lanes if lane.vehicles}
                    sim.step()
                    for lane, head in queued.items():
                        if head not in lane.vehicles:
                            self.assertGreaterEqual(tick - last.get(lane, -2), 2)
                            last[lane] = tick
                            self.assertEqual(lane.free_at, tick + 2)
                self.assertTrue(last)

    def narrow_scenario(self, vehicles, lanes=("L", "S", "S", "R"), **extra):
        """One junction with a 400 m western road that has two lanes until it widens."""
        with (ROOT / "map_road_importer/extracted/bucheon_map.json").open(encoding="utf-8") as source:
            scenario = json.load(source)
        scenario.pop("demand_presets")
        scenario["edge_lanes"]["A-B:forward"] = list(lanes)
        scenario["midblock_lanes"] = {"A-B:forward": 2}
        ends = {"L": ("B.N", []), "S": ("C.E", ["B-C:forward"]), "R": ("E.S", ["B-E:forward"])}
        scenario["vehicles"] = [
            {"id": f"{turn}{i}", "start": "A.W", "destination": ends[turn][0],
             "path": ["A-B:forward", *ends[turn][1]], "spawn_time": i} for i, turn in enumerate(vehicles)]
        return {**scenario, **extra}

    def test_shared_lanes_split_into_straight_and_right(self):
        self.assertEqual(feeders([(0,), (1,), (1,), (2,)], 2), (0, 0, 1, 1))
        self.assertEqual(feeders([(0,), (1,), (2,)], 2), (0, 1, 1))
        self.assertEqual(feeders([(0,), (1,), (1, 2)], 2), (0, 0, 1))
        self.assertEqual(feeders([(0,), *[(1,)] * 5, (2,)], 5), (0, 0, 1, 2, 3, 4, 4))

    def approach_of(self, sim, road="A-B:forward"):
        return next(edge.approach for node in sim.intersections for edge in node.inward_edges
                    if edge is not None and edge.id == road)

    def test_a_full_approach_lane_holds_later_cars_for_other_turns(self):
        # Straight cars wait at a red light; a right turn that entered last can always go once it gets through.
        for waiting, passes in ((10, True), (11, False)):
            with self.subTest(waiting=waiting):
                sim = current.load_scenario(self.narrow_scenario("S" * waiting + "R", lanes=("L", "S", "R")))
                approach = self.approach_of(sim)
                left, straight, right = approach.lanes
                self.assertEqual([lane.vehicle_capacity for lane in approach.lanes], [10] * 3)
                through = approach.through.lanes[1]
                self.assertEqual(through.feeds, (straight, right))
                vehicles = sorted((v for _, v in sim.pending), key=lambda v: v.input_order)
                sim.pending.clear()
                for vehicle in vehicles:  # place the whole queue on the shared lane
                    vehicle.progression = vehicle.path.index(approach.through) + 1
                    vehicle.queued_since = 0
                    through.vehicles.append(vehicle)
                sim.control = SimpleNamespace(
                    policy="greedy", patterns_at=lambda node: (Pattern(((False,) * 3,) * 4),),
                    phase_at=lambda node, tick, choices=None: 0)
                for _ in range(80):
                    sim.step()
                self.assertEqual(len(straight.vehicles), 10)
                self.assertEqual(not through.vehicles, passes)
                self.assertEqual(vehicles[-1] in right.vehicles, passes)

    def test_a_shared_lane_releases_one_car_per_headway(self):
        sim = current.load_scenario(self.narrow_scenario("SRSRSRSR", lanes=("L", "S", "R")))
        through = self.approach_of(sim).through.lanes[1]
        released = []
        for tick in range(400):
            head = through.vehicles[0] if through.vehicles else None
            sim.step()
            if head is not None and head not in through.vehicles:
                released.append(tick)
        self.assertEqual(len(released), 8)
        self.assertTrue(all(b - a >= 2 for a, b in zip(released, released[1:])))

    def test_cars_choose_a_through_lane_by_the_whole_line_ahead(self):
        sim = current.load_scenario(self.narrow_scenario("SSSS"))
        approach = self.approach_of(sim)
        _, beside_left, beside_right, _ = approach.lanes
        waiting = [vehicle for _, vehicle in sim.pending]
        beside_left.vehicles.extend(waiting[:2])
        self.assertIs(approach.through.pick_lane(1, {}), approach.through.lanes[1])
        beside_right.vehicles.extend(waiting[:3])
        self.assertIs(approach.through.pick_lane(1, {}), approach.through.lanes[0])

    def test_waiting_time_includes_the_hold_at_the_fork(self):
        sim = current.load_scenario(self.narrow_scenario("S"))
        approach, vehicle = self.approach_of(sim), sim.pending[0][1]
        vehicle.progression = vehicle.path.index(approach)
        vehicle.queued_since = 100  # reached the fork at 100 and passed it 30 ticks later
        vehicle.advance_to(approach, 130)
        self.assertEqual(vehicle.queued_since, 130 + approach.travel_ticks)
        self.assertEqual(vehicle.waiting_since, 100 + approach.travel_ticks)
        vehicle.advance_to(vehicle.next_edge, 200)
        self.assertEqual(vehicle.waiting_since, vehicle.queued_since)

    def test_max_pressure_measures_a_split_road_from_junction_to_junction(self):
        sim = current.load_scenario(self.narrow_scenario("SSSS"))
        approach, waiting = self.approach_of(sim), [vehicle for _, vehicle in sim.pending]
        approach.lanes[1].vehicles.extend(waiting[:1])
        approach.through.lanes[0].vehicles.extend(waiting[1:])
        for part in (approach, approach.through):
            self.assertEqual(storage_pressure(part), 4 / (2 * 71 + 4 * 10))
        with (ROOT / "map_road_importer/extracted/bucheon_map.json").open(encoding="utf-8") as source:
            bucheon = current.load_scenario(json.load(source))
        # Entry roads count the cars that fit in the last 60 m, whether the road widens there or not.
        plain = next(edge for node in bucheon.intersections for edge in node.inward_edges
                     if edge is not None and edge.id == "F.E:in")
        for entry in (self.approach_of(bucheon, "A.N:in"), plain):
            self.assertEqual(storage_pressure(entry), 0)
            entry.lanes[0].vehicles.append(waiting[0])
            self.assertEqual(storage_pressure(entry), 1 / (10 * len(entry.lanes)))
        plain.lanes[0].vehicles.extend(waiting * 50)
        self.assertEqual(storage_pressure(plain), 1)

    def test_a_split_road_keeps_its_length_and_travel_time(self):
        wide = self.narrow_scenario("S")
        narrow = current.load_scenario(wide)
        full = current.load_scenario({key: value for key, value in wide.items() if key != "midblock_lanes"})
        approach = self.approach_of(narrow)
        road = next(edge for node in full.intersections for edge in node.outward_edges if edge.id == "A-B:forward")
        self.assertEqual(approach.travel_ticks + approach.through.travel_ticks, road.travel_ticks)
        self.assertEqual([lane.vehicle_capacity for lane in approach.through.lanes], [71, 71])
        self.assertEqual(approach.through.shape[-1], approach.shape[0])
        self.assertEqual((approach.through.shape[0], approach.shape[-1]), (road.shape[0], road.shape[-1]))
        times = [sim.run(400)["mean_delay"] for sim in (narrow, full)]
        self.assertEqual(*times)
        # A widened part as long as the road leaves nothing to split.
        long = current.load_scenario({**wide, "turn_bay_m": 1000})
        self.assertFalse(any(node.fork_of for node in long.intersections))

    def test_every_policy_finishes_on_widening_roads(self):
        for policy in ("bucheon_tod", "round_robin", "fifo", "greedy", "max_pressure", "webster", "mpc_greedy",
                       "dp_approx", "dp_greedy"):
            with self.subTest(policy=policy):
                scenario = {**self.narrow_scenario("SSRLSR" * 5), "turn_bay_m": 6}
                result = compare_for_web(scenario, 3000, policies=[policy])[policy]
                self.assertTrue(result["complete"])
                self.assertEqual(set(result["evaluation"]["throughput_by_intersection"]), set("ABCDEF"))

    def test_page_data_shows_a_split_road_as_one(self):
        result = simulate_for_web(self.narrow_scenario("SSRLSR" * 3), 2000)
        self.assertEqual(set(result["patterns"]), set("ABCDEF"))
        self.assertEqual(result["geometry"]["midblock"]["A-B:forward"]["feeders"], [0, 0, 1, 1])
        self.assertEqual(result["geometry"]["edge_lane_counts"]["A-B:forward"], 4)
        text = json.dumps(result)
        self.assertNotIn(":approach", text)
        self.assertNotIn(":fork", text)
        for frame in result["frames"]:
            shown = [v for *_, cars in frame["queues"] for v in cars] + [entry[0] for entry in frame["transit"]]
            shown += [v for *_, cars in frame["through"] for v, _ in cars]
            self.assertEqual(len(shown), len(set(shown)))

    def test_route_search_crosses_split_roads(self):
        with (ROOT / "map_road_importer/extracted/bucheon_map.json").open(encoding="utf-8") as source:
            scenario = json.load(source)
        self.assertEqual(current.find_vehicle_path(scenario, "A.W", "C.E"), ["A-B:forward", "B-C:forward"])

    def test_midblock_lane_settings_are_checked(self):
        scenario = self.narrow_scenario("S")
        for extra in ({"midblock_lanes": {"A-B:forward": 0}}, {"midblock_lanes": {"A-B:forward": 5}},
                      {"midblock_lanes": {"missing": 2}}, {"turn_bay_m": 5}):
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                current.load_scenario({**scenario, **extra})
        with self.assertRaises(ValueError):
            simulate_for_web({"rows": 1, "cols": 1, "vehicles": [], "edge_lanes": {"W0:in": ["S"]},
                              "midblock_lanes": {"W0:in": 1}}, 1)

    def test_exact_dp_search_limit_can_be_raised(self):
        for case in ("arterial__minimal", "complex__minimal"):
            scenario = self.scenario(case)
            for control in ({"policy": "dp_exact", "durations": [1] * 4}, {**scenario["control"], "policy": "dp_exact"}):
                with self.subTest(case=case, control=control), patch("geo_engine.algorithms.dp_exact.transition_limit",
                                                                     lambda size, scale=1: scale // 100 * 10 ** 6):
                    entry = {**scenario, "control": control}
                    low = compare_for_web(entry, 48, policies=["dp_exact"])["dp_exact"]
                    high = compare_for_web({**entry, "dp_search_scale": 100}, 48, policies=["dp_exact"])["dp_exact"]
                    self.assertIn("탐색 한도", low["planning_error"])
                    self.assertTrue(high["complete"])
        for scale in (0, 101, 1.5, True):
            with self.subTest(scale=scale), self.assertRaises(ValueError):
                simulate_for_web({**self.scenario("arterial__minimal"), "dp_search_scale": scale}, 1)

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
