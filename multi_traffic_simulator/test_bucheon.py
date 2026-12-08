import unittest

from geo_engine.simulator import load_scenario


def junction(control=None, vehicles=(), **settings):
    return load_scenario({"rows": 1, "cols": 1, "vehicles": vehicles,
                          "control": {"policy": "bucheon_adaptive", **(control or {})}, **settings})


def entries(arm, n, release=0):
    dest = {"N": "S", "E": "W"}[arm]
    return [{"id": f"{arm}{i}", "spawn_time": release, "path": [],
             "start": arm + "0", "destination": dest + "0"} for i in range(n)]


def first_cycle(sim):
    sim.step()
    plan = sim.control.plans[sim.intersections[0].point]
    return tuple(plan.boundaries)


class BucheonTests(unittest.TestCase):
    def test_demand_changes_green_without_changing_cycle_or_reading_future(self):
        quiet = first_cycle(junction())
        north = first_cycle(junction(vehicles=entries("N", 100)))
        east = first_cycle(junction(vehicles=entries("E", 100)))
        future = first_cycle(junction(vehicles=entries("N", 100, release=1)))
        self.assertEqual(future, quiet)
        self.assertGreater(north[0], quiet[0])
        self.assertLess(east[0], quiet[0])
        self.assertEqual(north[-1], east[-1])
        self.assertEqual(quiet[-1], 180)
        self.assertEqual(first_cycle(junction({"response": 0}, entries("N", 100))), quiet)

    def test_fixed_order_clearance_and_non_unit_step(self):
        sim = junction(time_step=0.5)
        node = sim.intersections[0]
        plan = sim.control.plans[node.point]
        phases = [sim.control.phase_at(node, tick) for tick in range(361)]
        self.assertEqual(phases[:76], [0] * 76)
        self.assertEqual(phases[76:84], [4] * 8)
        self.assertEqual(phases[-1], 0)
        self.assertFalse(any(any(row) for row in plan.patterns[4].allowed))

    def test_tod_transition_finishes_previous_cycle(self):
        sim = junction({"start_time": "09:59"})
        node = sim.intersections[0]
        sim.control.phase_at(node, 0)
        plan = sim.control.plans[node.point]
        first_end = plan.next_cycle
        for tick in range(1, first_end + 1):
            sim.control.phase_at(node, tick)
        self.assertEqual(plan.next_cycle - first_end, 170)

    def test_weekend_and_new_routes_use_existing_fifo_engine(self):
        sim = junction({"start_time": "22:00"}, entries("E", 3) + entries("N", 2))
        self.assertTrue(sim.run(600)["complete"])
        with self.assertRaises(ValueError):
            junction({"start_time": "25:00"})
        with self.assertRaises(ValueError):
            junction({"response": True})

    def test_fallback_serves_each_incoming_leg_separately(self):
        geo = {"nodes": {"Y": [37, 127]}, "signalized_nodes": ["Y"], "roads": [], "ports": {}}
        for i, end in enumerate(([37.001, 127], [36.999, 126.999], [36.999, 127.001])):
            geo["ports"][str(i)] = {"node": "Y", "shape": [[37, 127], end]}
        sim = junction(geographic=geo)
        node = sim.intersections[0]
        patterns = sim.control.patterns_at(node)
        self.assertEqual(len(patterns), 4)
        for i in range(3):
            self.assertEqual([k for k, row in enumerate(patterns[i].allowed) if any(row)], [i])
        self.assertFalse(any(any(row) for row in patterns[-1].allowed))

    def test_blocked_fifo_head_does_not_demand_green(self):
        events = [{"id": f"V{i}", "start": "N0", "destination": "E0", "path": ["0,0->0,1"],
                   "spawn_time": 0} for i in range(5)]
        sim = junction(vehicles=events, cols=2, lane_capacity=[1, 1, 1])
        node = sim.intersections[0]
        plan = sim.control.plans[node.point]
        # Spawn without discharging, then fill the exact receiving lane.
        for _, vehicle in sim.pending:
            vehicle.start.spawn(vehicle, 0, 0)
        vehicle = sim.pending[0][1]
        self.assertEqual(sum(plan.demand(node, 0, 4)), 5)
        lane = vehicle.next_edge.receiving_lane(vehicle)
        lane.vehicles.append(vehicle)
        self.assertEqual(sum(plan.demand(node, 0, 4)), 0)

    def test_right_turn_waits_during_change_interval(self):
        sim = junction(vehicles=[{"id": "R", "start": "N0", "destination": "W0", "path": [], "spawn_time": 38}])
        events = [sim.step() for _ in range(43)]
        self.assertEqual([e["arrived"] for e in events[38:42]], [[]] * 4)
        self.assertEqual(events[42]["arrived"], ["R"])
