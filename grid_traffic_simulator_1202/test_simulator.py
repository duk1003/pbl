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
        young.ready_at = 0  # queued later than old, but already at the stop line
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
        sim.control.plan(sim)
        junction = sim.intersections[0]
        self.assertEqual(sim.control.controller.decide(sim.control.view, [junction]), {junction.point: 1})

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


def one_junction(vehicles, **control):
    return load_scenario({"rows": 1, "cols": 1, "time_step": 1, "vehicles": vehicles,
                          "control": {"policy": "round_robin", "durations": [3, 3, 1, 1], **control}})


EAST = {"id": "A", "start": "W0", "destination": "E0", "path": [], "spawn_time": 0}


class MetricTests(unittest.TestCase):
    def test_vehicle_held_at_red(self):
        # North-south through runs steps 0-2; the eastbound car crosses at step 3.
        result = one_junction([EAST]).run(50)
        metrics = result["metrics"]
        self.assertEqual(metrics["mean_delay"], 3)
        self.assertEqual(metrics["mean_wait"], 3)
        self.assertEqual((metrics["wait_p95"], metrics["wait_max"]), (3, 3))
        self.assertEqual(metrics["longest_stop_max"], 3)
        self.assertEqual(metrics["mean_stops"], 1)
        self.assertEqual(metrics["throughput_per_hour"], 900)  # 1 car in 4 s
        self.assertEqual(metrics["queue_max"]["W"], 1)
        self.assertEqual(metrics["queue_mean"]["W"], .75)
        self.assertEqual(metrics["delay_by_direction"]["W"], 3)
        self.assertIsNone(metrics["delay_by_direction"]["N"])
        self.assertEqual((metrics["worst_direction"], metrics["worst_direction_delay"]), ("W", 3))

    def test_vehicle_on_green_never_stops(self):
        south = {"id": "B", "start": "N0", "destination": "S0", "path": [], "spawn_time": 0}
        metrics = one_junction([south]).run(50)["metrics"]
        self.assertEqual((metrics["mean_wait"], metrics["mean_stops"], metrics["mean_delay"]), (0, 0, 0))

    def test_waits_are_seconds_and_cover_unfinished_vehicles(self):
        sim = load_scenario({"rows": 1, "cols": 1, "time_step": 2, "vehicles": [EAST],
                             "control": {"policy": "round_robin", "durations": [3, 3, 1, 1]}})
        metrics = sim.run(2)["metrics"]
        self.assertIsNone(metrics["mean_delay"])  # nobody arrived
        self.assertEqual(metrics["wait_max"], 4)  # two steps of 2 s


class ControllerInterfaceTests(unittest.TestCase):
    def setUp(self):
        from controllers import CONTROLLERS
        self.addCleanup(CONTROLLERS.pop, "test_policy", None)

    def register(self, decide, plan=None):
        from controllers import SignalController, register

        @register("test_policy")
        class TestPolicy(SignalController):
            calls = []

            def plan(self, view):
                self.calls.append(("plan", view.tick, len(view.upcoming())))
                if plan:
                    plan(self, view)

            def decide(self, view, due):
                self.calls.append(("decide", view.tick, [i.point for i in due]))
                return decide(self, view, due)
        return TestPolicy

    def test_plan_once_then_decide_when_phase_ends(self):
        from controllers import Decision
        policy = self.register(lambda self, view, due: {i.point: Decision(1, (2,)) for i in due})
        sim = one_junction([EAST], policy="test_policy")
        result = sim.run(50)
        self.assertEqual(result["arrival_times"]["A"], 0)  # east-west through from the start
        self.assertEqual(policy.calls[0], ("plan", 0, 1))
        self.assertEqual(policy.calls[1:], [("decide", 0, [(0, 0)])])
        self.assertEqual(result["controller"]["decisions"], 1)

    def test_static_plan_can_replay_a_schedule(self):
        from controllers import Decision

        def plan(self, view):
            self.schedule = iter([Decision(0, (3,)), Decision(1, (1,))])
        policy = self.register(lambda self, view, due: {i.point: next(self.schedule) for i in due}, plan)
        result = one_junction([EAST], policy="test_policy").run(50)
        self.assertEqual(result["arrival_times"]["A"], 3)
        self.assertEqual([call[1] for call in policy.calls[1:]], [0, 3])

    def test_invalid_decisions_are_rejected(self):
        from controllers import Decision
        for decision, message in ((7, "0~3"), (Decision(0, (0,)), "단계 길이"), (None, "0~3")):
            with self.subTest(decision=decision):
                self.register(lambda self, view, due, d=decision: {i.point: d for i in due})
                with self.assertRaisesRegex(ValueError, message):
                    one_junction([EAST], policy="test_policy").run(5)

    def test_decision_cannot_shorten_walk_time(self):
        from controllers import Decision
        self.register(lambda self, view, due: {i.point: Decision(0, (5,)) for i in due})
        sim = load_scenario({"rows": 1, "cols": 1, "time_step": 1, "pedestrian": {}, "vehicles": [EAST],
                             "control": {"policy": "test_policy", "durations": [27, 27, 1, 1]}})
        with self.assertRaisesRegex(ValueError, "보행 최소 시간"):
            sim.run(5)


class ApproachSchemeTests(unittest.TestCase):
    def scenario(self, vehicles, stages=(1, 1, 1), policy="round_robin", **extra):
        return {"rows": 1, "cols": 1, "time_step": 1, "vehicles": vehicles,
                "control": {"policy": policy, "scheme": "approach", "stages": list(stages)}, **extra}

    def test_round_robin_serves_approaches_clockwise_from_north(self):
        # Order north, east, south, west, 3 steps each: the west approach starts at step 9.
        sim = load_scenario(self.scenario([EAST]))
        events = []
        result = sim.run(50, events.append)
        self.assertEqual(result["arrival_times"]["A"], 9)
        self.assertEqual([event["phases"]["0,0"] for event in events[:4]], [0, 1, 2, 3])

    def test_left_turn_waits_for_the_through_and_left_stage(self):
        left = {"id": "L", "start": "W0", "destination": "N0", "path": [], "spawn_time": 0}
        self.assertEqual(load_scenario(self.scenario([left])).run(50)["arrival_times"]["L"], 10)

    def test_walk_time_applies_to_the_whole_approach_phase(self):
        with self.assertRaisesRegex(ValueError, "보행 시간 27초"):
            load_scenario(self.scenario([EAST], (1, 2, 1), pedestrian={}))
        sim = load_scenario(self.scenario([EAST], (10, 16, 1), pedestrian={}))
        self.assertTrue(sim.run(500)["complete"])

    def test_walk_signal_uses_crosswalks_free_for_the_whole_phase(self):
        # North through then through + left: north, south and east legs are used, west walks.
        sim = load_scenario(self.scenario([EAST], (1, 26, 1), pedestrian={}))
        self.assertEqual(sim.step()["crosswalks"]["0,0"], [False, False, True, False])
        all_red = sim.control.phases[0].stages[2].pattern
        self.assertEqual(sim.pedestrian.crosswalks((all_red,)), (False,) * 4)

    def test_every_policy_finishes_the_example(self):
        base = json.loads(Path(__file__).with_name("scenario.json").read_text(encoding="utf-8"))
        for policy in ("fifo", "greedy", "round_robin", "max_pressure"):
            for control in ({"durations": [6, 6, 2, 2]}, {"scheme": "approach", "stages": [3, 8, 1]}):
                with self.subTest(policy=policy, control=control):
                    result = load_scenario({**base, "control": {"policy": policy, **control}}).run(5000)
                    self.assertTrue(result["complete"], result["arrived"])


class MaxPressureTests(unittest.TestCase):
    def test_prefers_longer_queue_and_skips_blocked_phases(self):
        vehicles = [{"id": f"N{i}", "start": "N0", "destination": "S0", "path": [], "spawn_time": 0}
                    for i in range(3)] + [{**EAST, "id": "E"}]
        sim = one_junction(vehicles, policy="max_pressure")
        self.assertEqual(sim.step()["phases"]["0,0"], 0)  # three southbound beat one eastbound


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
        # North through and right: the east and west crosswalks show walk, and
        # the north right turn exits through the west one.
        pattern[1][1] = pattern[1][2] = True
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


class TravelTimeTests(unittest.TestCase):
    def corridor(self, travel_steps, vehicles=1, capacity=5, **extra):
        return load_scenario({
            "rows": 1, "cols": 2, "time_step": 1, "travel_steps": travel_steps,
            "lane_capacity": [capacity] * 3, "control": {"policy": "fifo", "durations": [1] * 4},
            "vehicles": [{"id": f"V{i}", "start": "W0", "destination": "E0", "path": ["0,0->0,1"],
                          "spawn_time": 0} for i in range(vehicles)], **extra})

    def run_events(self, sim, steps=60):
        events = []
        result = sim.run(steps, events.append)
        return result, events

    def test_vehicle_drives_before_reaching_next_stop_line(self):
        sim = self.corridor(3)
        result, events = self.run_events(sim)
        crossings = [index for index, event in enumerate(events) if ("V0", "0,0->0,1") in event["moved"]]
        exit_step = next(index for index, event in enumerate(events) if ("V0", "E0:out") in event["moved"])
        self.assertTrue(result["complete"])
        self.assertGreaterEqual(exit_step - crossings[0], 1 + 3)

    def test_zero_travel_time_keeps_previous_timing(self):
        sim = self.corridor(0)
        _, events = self.run_events(sim)
        crossing = next(index for index, event in enumerate(events) if ("V0", "0,0->0,1") in event["moved"])
        self.assertIn(("V0", "E0:out"), events[crossing + 1]["moved"])

    def test_driving_is_not_waiting(self):
        driving, idle = self.corridor(10), self.corridor(0)
        driving.run(60)
        idle.run(60)
        vehicle_driving, vehicle_idle = driving.arrivals[0], idle.arrivals[0]
        self.assertEqual(vehicle_driving.waited, vehicle_idle.waited)
        self.assertEqual(driving.free_flow_steps(vehicle_driving), idle.free_flow_steps(vehicle_idle) + 10)
        self.assertEqual(driving.metrics()["mean_delay"], idle.metrics()["mean_delay"])

    def test_driving_vehicles_hold_road_space(self):
        sim = self.corridor(5, vehicles=2, capacity=1, lane_counts={"L": 0, "S": 1, "R": 0, "LS": 0})
        _, events = self.run_events(sim, 40)
        first = next(index for index, event in enumerate(events) if ("V0", "0,0->0,1") in event["moved"])
        second = next(index for index, event in enumerate(events) if ("V1", "0,0->0,1") in event["moved"])
        left = next(index for index, event in enumerate(events) if ("V0", "E0:out") in event["moved"])
        # The one-car road stays full while V0 drives and waits, so V1 enters only after V0 leaves.
        self.assertGreaterEqual(left - first, 1 + 5)
        self.assertGreater(second, left)

    def test_not_deadlocked_while_vehicles_drive(self):
        result, _ = self.run_events(self.corridor(30))
        self.assertTrue(result["complete"])
        self.assertFalse(result["deadlocked"])

    def test_travel_steps_and_edge_override(self):
        sim = load_scenario({"rows": 1, "cols": 2, "time_step": 2, "travel_steps": 3,
                             "edge_travel_steps": {"0,1->0,0": 10}, "vehicles": []})
        edges = {edge.id: edge for intersection in sim.intersections for edge in intersection.inward_edges}
        self.assertEqual(edges["0,0->0,1"].travel_steps, 3)
        self.assertEqual(edges["0,1->0,0"].travel_steps, 10)
        self.assertEqual(edges["W0:in"].travel_steps, 0)

    def test_invalid_travel_times(self):
        for extra in ({"travel_steps": -1}, {"travel_steps": 1.5}, {"travel_steps": True},
                      {"edge_travel_steps": {"9,9->0,0": 3}}):
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                load_scenario({"rows": 1, "cols": 2, "vehicles": [], **extra})

    def test_view_separates_queue_from_approaching(self):
        from controllers import TrafficView
        sim = self.corridor(4)
        view = TrafficView(sim)
        while not sim.arrivals:
            sim.step()
            east = sim.intersections[1]
            approaching = view.approaching(east, 2)  # the approach from the west
            if approaching:
                self.assertEqual(view.queue(east, 2), 0)
                self.assertEqual(view.heads(east), [])
                self.assertEqual(view.travel_steps(east, 2), 4)
                self.assertTrue(all(0 < steps <= 5 for steps, _ in approaching))
                return
        self.fail("vehicle never drove on the connecting road")


if __name__ == "__main__":
    unittest.main()
