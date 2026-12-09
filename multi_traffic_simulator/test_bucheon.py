import unittest

from geo_engine.simulator import load_scenario


def junction(control=None, vehicles=(), **settings):
    return load_scenario({"rows": 1, "cols": 1, "vehicles": vehicles,
                          "control": {"policy": "bucheon_tod", **(control or {})}, **settings})


def entries(arm, n, release=0):
    dest = {"N": "S", "E": "W"}[arm]
    return [{"id": f"{arm}{i}", "spawn_time": release, "path": [],
             "start": arm + "0", "destination": dest + "0"} for i in range(n)]


def first_cycle(sim):
    sim.step()
    plan = sim.control.plans[sim.intersections[0].point]
    return tuple(plan.boundaries)


class BucheonTests(unittest.TestCase):
    def test_signal_sequence_is_independent_of_demand_across_cycles(self):
        cases = [junction(), junction(vehicles=entries("N", 100)), junction(vehicles=entries("E", 100)),
                 junction(vehicles=entries("N", 50, release=200))]
        sequences = [[sim.step()["phases"]["0,0"] for _ in range(540)] for sim in cases]
        for sequence in sequences[1:]:
            self.assertEqual(sequence, sequences[0])
        self.assertEqual(sequences[0][:38], [0] * 38)
        self.assertEqual(sequences[0][:180], sequences[0][180:360])

    def test_previously_saved_input_uses_the_same_tod_plan(self):
        old = junction({"policy": "bucheon_adaptive", "response": 0.9}, entries("N", 100))
        self.assertEqual(first_cycle(old), first_cycle(junction()))
        self.assertEqual(old.control.policy, "bucheon_tod")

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

    def test_right_turn_waits_during_change_interval(self):
        sim = junction(vehicles=[{"id": "R", "start": "N0", "destination": "W0", "path": [], "spawn_time": 38}])
        events = [sim.step() for _ in range(43)]
        self.assertEqual([e["arrived"] for e in events[38:42]], [[]] * 4)
        self.assertEqual(events[42]["arrived"], ["R"])
