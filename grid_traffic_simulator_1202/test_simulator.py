import json
import unittest
from collections import defaultdict
from pathlib import Path
from random import Random
from unittest.mock import patch

from simulator import demo_vehicles, load_scenario, simple_route_options


class SignalCongestionTests(unittest.TestCase):
    def make_closed_ring(self, future_vehicle=False):
        routes = [
            ("W0", "W1", ["0,0->0,1", "0,1->1,1", "1,1->1,0"]),
            ("N1", "N0", ["0,1->1,1", "1,1->1,0", "1,0->0,0"]),
            ("E1", "E0", ["1,1->1,0", "1,0->0,0", "0,0->0,1"]),
            ("S0", "S1", ["1,0->0,0", "0,0->0,1", "0,1->1,1"]),
        ]
        vehicles = [{"id": str(i), "start": start, "destination": destination,
                     "path": path, "spawn_time": 0}
                    for i, (start, destination, path) in enumerate(routes)]
        if future_vehicle:
            vehicles.append({"id": "later", "start": "N0", "destination": "W0",
                             "path": [], "spawn_time": 5})
        sim = load_scenario({"rows": 2, "cols": 2, "lane_capacity": [1, 1, 1],
                             "control": {"policy": "round_robin", "durations": [2, 2, 2, 1]},
                             "vehicles": vehicles})
        for _ in routes:
            _, vehicle = sim.pending.popleft()
            vehicle.start.spawn(vehicle, 0, 0)
            for lane in vehicle.start.lanes:
                if lane.vehicles:
                    lane.vehicles.popleft()
                    break
            vehicle.path[0].put(vehicle, 0, 0)
        return sim

    def test_closed_ring_stops_without_running_to_step_limit(self):
        sim = self.make_closed_ring()
        frames = []
        result = sim.run(10000, frames.append)
        self.assertTrue(result["deadlocked"])
        self.assertFalse(result["complete"])
        self.assertEqual(result["steps"], 1)
        self.assertEqual(result["deadlock_step"], len(frames))
        self.assertTrue(frames[-1]["deadlocked"])
        self.assertFalse(frames[-1]["moved"])

    def test_future_spawns_are_not_discarded_when_existing_traffic_is_blocked(self):
        sim = self.make_closed_ring(future_vehicle=True)
        result = sim.run(10000)
        self.assertTrue(result["deadlocked"])
        self.assertIn("later", result["arrival_times"])
        self.assertEqual(result["pending"], 0)

    def test_long_red_is_not_deadlock_and_state_is_checked_only_once(self):
        sim = load_scenario({"rows": 1, "cols": 1,
                             "control": {"policy": "round_robin", "durations": [50, 1, 1, 1]},
                             "vehicles": [{"id": "red", "start": "W0", "destination": "E0",
                                           "path": [], "spawn_time": 0}]})
        with patch.object(sim, "no_possible_crossing", wraps=sim.no_possible_crossing) as check:
            result = sim.run(10000)
        self.assertTrue(result["complete"])
        self.assertFalse(result["deadlocked"])
        self.assertEqual(result["steps"], 51)
        self.assertEqual(check.call_count, 1)

    def test_step_limit_and_empty_network_are_not_deadlock(self):
        for vehicles in ([], [{"id": "later", "start": "W0", "destination": "E0",
                               "path": [], "spawn_time": 100}]):
            sim = load_scenario({"rows": 1, "cols": 1, "vehicles": vehicles})
            result = sim.run(10)
            self.assertFalse(result["deadlocked"])
            self.assertIsNone(result["deadlock_step"])

    def make_congested_intersection(self, policy):
        sim = load_scenario({
            "rows": 1, "cols": 3, "lane_capacity": [1, 1, 1],
            "control": {"policy": policy, "durations": [1] * 4},
            "vehicles": [
                {"id": "old", "start": "W0", "destination": "E0",
                 "path": ["0,0->0,1", "0,1->0,2"], "spawn_time": 0},
                {"id": "young", "start": "N0", "destination": "S0",
                 "path": [], "spawn_time": 0},
                {"id": "filler", "start": "W0", "destination": "E0",
                 "path": ["0,0->0,1", "0,1->0,2"], "spawn_time": 0},
            ],
        })
        old, young, filler = [vehicle for _, vehicle in sim.pending]
        sim.pending.clear()
        old.start.spawn(old, 0, 0)
        young.start.spawn(young, 1, 1)
        filler.path[0].put(filler, 0, 0)
        return sim, filler

    def test_blocked_oldest_does_not_hold_other_approach_at_red(self):
        for policy in ("fifo", "greedy"):
            with self.subTest(policy=policy):
                sim, _ = self.make_congested_intersection(policy)
                event = sim.step()
                self.assertEqual(event["phases"]["0,0"], 0)
                self.assertIn("young", event["arrived"])
                self.assertNotIn("old", dict(event["moved"]))

    def test_fifo_still_prioritizes_oldest_when_space_is_available(self):
        sim, filler = self.make_congested_intersection("fifo")
        for lane in filler.path[0].lanes:
            lane.vehicles.clear()
        self.assertEqual(sim.control.choose(sim.intersections[0], 0), 1)

    def test_dense_demo_drains_without_exceeding_lane_capacity(self):
        base = json.loads(Path(__file__).with_name("scenario.json").read_text(encoding="utf-8"))
        with patch("simulator.Random", return_value=Random(0)):
            vehicles = demo_vehicles(base)
        for policy in ("fifo", "greedy", "round_robin"):
            with self.subTest(policy=policy):
                scenario = {**base, "control": {"policy": policy, "durations": [1] * 4},
                            "vehicles": [{**vehicle, "id": f"{wave}_{vehicle['id']}"}
                                         for wave in range(5) for vehicle in vehicles]}
                sim = load_scenario(scenario)
                def check_queues(event):
                    ids = [vehicle_id for vehicle_id, _ in event["moved"]]
                    self.assertEqual(len(ids), len(set(ids)))
                    for intersection in sim.intersections:
                        for edge in intersection.inward_edges:
                            for lane in edge.lanes:
                                if lane.vehicle_capacity is not None:
                                    self.assertLessEqual(len(lane.vehicles), lane.vehicle_capacity)
                summary = sim.run(2000, check_queues)
                self.assertTrue(summary["complete"], summary)
                self.assertEqual(summary["arrived"], 1800)


class RouteGenerationTests(unittest.TestCase):
    def check(self, scenario):
        with patch("simulator.Random", side_effect=lambda *args: Random(1)):
            vehicles = demo_vehicles(scenario)
        self.assertEqual(len(vehicles), scenario["vehicle_count"])
        load_scenario({**scenario, "vehicles": vehicles})  # rejects U-turns and broken paths
        sim = load_scenario({**scenario, "vehicles": []})
        reachable = {}
        for intersection in sim.intersections:
            for start in intersection.inward_edges:
                if start.tail is None:
                    reachable[start.id[:-3]] = dict(simple_route_options(
                        {i.point: i for i in sim.intersections}, start))
        seen = defaultdict(set)
        for vehicle in vehicles:
            points = [vehicle["path"][0].split("->")[0]] if vehicle["path"] else []
            points += [edge.split("->")[1] for edge in vehicle["path"]]
            self.assertEqual(len(points), len(set(points)), vehicle)
            self.assertNotEqual(vehicle["start"], vehicle["destination"])
            # Never longer than the route a full search finds.
            self.assertLessEqual(len(vehicle["path"]),
                                 len(reachable[vehicle["start"]][vehicle["destination"]]))
            seen[vehicle["start"]].add(vehicle["destination"])
        for start, destinations in seen.items():
            self.assertEqual(destinations, set(reachable[start]), start)

    def test_routes_are_simple_shortest_and_cover_every_destination(self):
        self.check({"rows": 3, "cols": 4, "vehicle_count": 3000})

    def test_routes_without_left_lanes_use_only_simple_routes(self):
        self.check({"rows": 3, "cols": 3, "vehicle_count": 2000,
                    "lane_counts": {"L": 0, "S": 1, "R": 1, "LS": 0}})

    def test_sparse_layout(self):
        self.check({"rows": 3, "cols": 3, "vehicle_count": 1000,
                    "layout": [[0, 0], [0, 1], [1, 1], [2, 1], [2, 2]]})


class PedestrianTests(unittest.TestCase):
    # A car from the north turning right leaves through the west leg.
    RIGHT_TURN = {"id": "R", "start": "N0", "destination": "W0", "path": [], "spawn_time": 0}

    def arrival(self, durations, pedestrian=None, policy="round_robin"):
        # One-second steps keep the expected times equal to the walk-time arithmetic.
        scenario = {"rows": 1, "cols": 1, "time_step": 1, "vehicles": [self.RIGHT_TURN],
                    "control": {"policy": policy, "durations": durations}}
        if pedestrian is not None:
            scenario["pedestrian"] = pedestrian
        return load_scenario(scenario).run(500)["arrival_times"]["R"]

    def test_right_turn_is_free_without_pedestrians(self):
        self.assertEqual(self.arrival([27, 27, 1, 1]), 0)

    def test_right_turn_waits_for_exit_crosswalk_walk_signal(self):
        # North-south through gives the west crosswalk 27 s (7 + 20 m / 1 m/s) of walk time.
        self.assertEqual(self.arrival([27, 27, 1, 1], {}), 27)
        # After the walk time the right turn proceeds within the same phase.
        self.assertEqual(self.arrival([40, 27, 1, 1], {}), 27)

    def test_both_mode_also_checks_entry_crosswalk(self):
        # East-west through gives the north crosswalk a walk signal; the left-turn phase frees it.
        self.assertEqual(self.arrival([27, 27, 1, 1], {"right_turn_check": "both"}), 54)

    def test_walk_time_uses_crosswalk_length_and_speed(self):
        self.assertEqual(self.arrival([32, 32, 1, 1], {"walk_speed": 0.8}), 32)

    def test_phase_shorter_than_walk_time_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "남북 직진"):
            self.arrival([10, 27, 1, 1], {})
        with self.assertRaisesRegex(ValueError, "최소 4초"):
            self.arrival([27, 27, 1, 1], {"entry_time": 3})

    def test_time_step_converts_steps_to_seconds(self):
        sim = load_scenario({"rows": 1, "cols": 1, "time_step": 2, "pedestrian": {},
                             "control": {"policy": "round_robin", "durations": [14, 14, 1, 1]},
                             "vehicles": [self.RIGHT_TURN]})
        self.assertEqual(sim.run(500)["arrival_times"]["R"], 28)

    def test_default_step_is_two_seconds(self):
        sim = load_scenario({"rows": 1, "cols": 1, "pedestrian": {}, "vehicles": [self.RIGHT_TURN],
                             "control": {"policy": "round_robin", "durations": [14, 14, 1, 1]}})
        self.assertEqual(sim.time_step, 2)
        # 27 s of walking covers steps 0-13, so the turn leaves at step 14 = 28 s.
        self.assertEqual(sim.run(500)["arrival_times"]["R"], 28)
        with self.assertRaisesRegex(ValueError, "남북 직진 26초"):
            load_scenario({"rows": 1, "cols": 1, "pedestrian": {}, "vehicles": [],
                           "control": {"policy": "round_robin", "durations": [13, 14, 1, 1]}})

    def test_default_preset_cycle_shows_each_phase_for_one_step(self):
        sim = load_scenario({"rows": 1, "cols": 1, "vehicles": []})
        phases = [sim.step()["phases"]["0,0"] for _ in range(4)]
        self.assertEqual(phases, [0, 1, 2, 3])

    def preset(self, duration):
        pattern = [[False] * 3 for _ in range(4)]
        pattern[1][2] = True  # north right turn only; every crosswalk shows walk
        return load_scenario({"rows": 1, "cols": 1, "time_step": 1, "pedestrian": {},
                              "signals": {"patterns": [pattern], "durations": [duration]},
                              "vehicles": [self.RIGHT_TURN]}).run(500)

    def test_preset_right_turn_waits_then_moves(self):
        self.assertEqual(self.preset(30)["arrival_times"]["R"], 27)

    def test_permanent_walk_signal_is_reported_as_deadlock(self):
        result = self.preset(27)
        self.assertTrue(result["deadlocked"])
        self.assertEqual(result["arrived"], 0)

    def test_events_report_crosswalks_and_stopped_right_turns(self):
        sim = load_scenario({"rows": 1, "cols": 1, "time_step": 1, "pedestrian": {},
                             "vehicles": [self.RIGHT_TURN],
                             "control": {"policy": "round_robin", "durations": [27, 27, 1, 1]}})
        event = sim.step()
        self.assertEqual(event["crosswalks"]["0,0"], [True, False, True, False])
        self.assertEqual(event["pedestrian_stops"], [("R", "W0:out")])


if __name__ == "__main__":
    unittest.main()
