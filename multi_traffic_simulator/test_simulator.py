import json
import unittest
from pathlib import Path
from random import Random
from unittest.mock import patch

from geo_engine.simulator import load_scenario as load_geo_scenario
from geo_engine.web import compare_for_web

from simulator import demo_vehicles, load_scenario


class SignalCongestionTests(unittest.TestCase):
    def test_max_pressure_example_drains_faster_than_greedy(self):
        path = Path(__file__).with_name("max_pressure_example.json")
        results = compare_for_web(json.loads(path.read_text(encoding="utf-8")), max_steps=100)
        greedy, pressure = results["greedy"], results["max_pressure"]
        self.assertTrue(greedy["complete"])
        self.assertTrue(pressure["complete"])
        self.assertLess(pressure["mean_travel_time"], greedy["mean_travel_time"])
        self.assertLess(pressure["steps"], greedy["steps"])

    def test_max_pressure_selects_by_pressure_without_waiting_priority(self):
        for tick, north_count, expected in ((20, 1, "new_0"), (22, 1, "old"), (22, 2, "new_0")):
            with self.subTest(tick=tick, north_count=north_count):
                sim = load_geo_scenario({
                    "rows": 1, "cols": 1,
                    "control": {"policy": "max_pressure", "pattern": "none", "starvation_steps": 1},
                    "vehicles": [
                        {"id": "old", "start": "W0", "destination": "E0", "path": [], "spawn_time": 0},
                        *({"id": f"new_{i}", "start": "N0", "destination": "S0", "path": [], "spawn_time": 20}
                          for i in range(north_count)),
                    ],
                })
                _, old = sim.pending.popleft()
                old.start.spawn(old, 0, 0)
                sim.tick = tick
                self.assertEqual(sim.step()["arrived"], [expected])

    def test_pedestrian_crossing_blocks_conflicting_vehicles_and_clears(self):
        scenario = {"rows": 1, "cols": 1, "signals": {"patterns": [[[True] * 3 for _ in range(4)]],
                                                        "durations": [1]},
                    "vehicles": [{"id": id, "start": start, "destination": end, "path": [], "spawn_time": 0}
                                 for id, start, end in (("entering", "E0", "W0"), ("leaving", "W0", "E0"),
                                                        ("clear", "N0", "S0"))]}
        inactive = load_scenario(scenario).step()
        self.assertEqual(set(inactive["arrived"]), {"entering", "leaving", "clear"})
        sim = load_scenario({**scenario, "pedestrians": True})
        first = sim.step()
        self.assertEqual(first["pedestrian_crossings"], [("0,0", 0)])
        self.assertEqual(set(first["pedestrian_yields"]), {"entering", "leaving"})
        self.assertEqual(first["arrived"], ["clear"])
        result = sim.run(50)
        self.assertTrue(result["complete"])
        self.assertFalse(result["deadlocked"])
        self.assertEqual(result["arrival_times"]["entering"], 5)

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


if __name__ == "__main__":
    unittest.main()
