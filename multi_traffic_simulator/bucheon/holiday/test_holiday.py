import unittest

from .demand import HALF, MONDAY, control_counts, movement_rows, totals
from .observations import ROOT, read


class HolidayDemandTests(unittest.TestCase):
    def test_baseline_movement_labels_match_original(self):
        rows = list(movement_rows(control_counts(), MONDAY, "mon_1700"))
        self.assertEqual(len(rows), 216)
        previous = {(int(r["start_s"]) + 1800, r["junction"], r["in_heading"], r["out_heading"]):
                    int(r["observed"]) for r in read(ROOT / "raw/movements.csv")
                    if r["case"] == "mon_pm" and int(r["start_s"]) < 3600}
        self.assertEqual({(t, j, h, o): v for _, t, _, j, h, o, v in rows if t}, previous)

    def test_missing_or_duplicate_is_not_a_zero(self):
        data = [r for r in read(ROOT / "raw/turn_counts_30min.csv")
                if r["totDtm"] == "2026-11-30 17:30:00" and r["vhclTyp"] == "전체"]
        self.assertEqual(len(totals(data, MONDAY + HALF, HALF, 1)), 24)
        for bad in (data[1:], data + data[:1]):
            with self.assertRaises(ValueError):
                totals(bad, MONDAY + HALF, HALF, 1)


class SignalTests(unittest.TestCase):
    def test_unavailable_date_is_not_reported_as_unchanged(self):
        from .signals import compare
        rows = list(compare())
        self.assertTrue(all(r["sep23_minus_mon_s"] is None for r in rows))
        cycles = [r for r in rows if r["kind"] == "cycle"]
        self.assertEqual(len(cycles), 18)
        self.assertTrue(all(r["sun_minus_mon_s"] == 0 for r in cycles))

    def test_changed_cycle_and_missing_records(self):
        from .signals import compare, HOLIDAY
        from datetime import timedelta
        rows = [{"nodeId": "BC002N0193", "totDtm": str(HOLIDAY + timedelta(seconds=180 * n)),
                 "cyclNo": n} for n in [0, 1, 2, 3, 6]]
        result = next(compare(rows))
        self.assertEqual(result["sep23_n"], 3)
        self.assertEqual(result["sep23_minus_mon_s"], 10)

    def test_matched_marker_comparison(self):
        from .signals import compare
        # Unit-test fixture only. No generated September observations are saved.
        rows = [dict(r, totDtm=r["totDtm"].replace("2026-11-30", "2026-09-23"))
                for r in read(ROOT / "signals/phase_queue_raw.csv") if r["case"] == "mon_pm"]
        gaps = [r for r in compare(phases=rows)
                if r["kind"] == "phase_gap" and r["sep23_status"] == "compared"]
        self.assertEqual(len(gaps), 19)
        self.assertTrue(all(r["sep23_minus_mon_s"] == 0 for r in gaps))


class SourceTests(unittest.TestCase):
    def test_public_request_uses_no_credentials(self):
        from .collect import request_for
        req = request_for(1, "BC002N0193", False, "unused")
        self.assertNotIn("X-api-key", req.headers)
        self.assertIn(b"sttcTypCd=030", req.data)
        self.assertIn(b"2026-09-23", req.data)
        api = request_for(3, "BC002N0193", True, "test")
        self.assertTrue(api.full_url.startswith("https://"))
        self.assertNotIn(b"sttcTypCd", api.data)
        self.assertNotIn(b"test", api.data)

    def test_wrong_day_rejected(self):
        import json
        from .collect import validate
        row = read(ROOT / "raw/turn_counts_30min.csv")[0]
        with self.assertRaises(ValueError):
            validate(json.dumps({"success": True, "data": [row]}), 1, "B")

    def test_incomplete_window_does_not_pass(self):
        from .congestion import window
        self.assertIsNone(window({i: {} for i in range(0, 60, 5)}, 0))
        self.assertIsNone(window({i: {} for i in [0, 30, 60, 65]}, 0))


class ScenarioTests(unittest.TestCase):
    def test_proxy_keeps_traffic_and_signal_plan(self):
        from .stress import scenario
        cars = ROOT / "holiday/control/cases/mon_1700.csv"
        control = scenario(cars, {})
        proxy = scenario(cars, {"AD": 45, "BE": 45})
        self.assertEqual(control["vehicles"], proxy["vehicles"])
        self.assertEqual(len(control["vehicles"]), 10763)
        self.assertEqual(control["control"], proxy["control"])
        self.assertEqual(proxy["control"]["start_time"], "17:00")
        self.assertFalse(proxy["experiment"]["holiday_turns_observed"])
        for a, b in zip(control["geographic"]["roads"], proxy["geographic"]["roads"]):
            self.assertEqual(a["estimated_speed_kph"]["backward"], b["estimated_speed_kph"]["backward"])
            self.assertEqual(a != b, a["id"] in ("A-D", "B-E"))

    def test_approach_label_variants(self):
        from .observations import arm_of
        self.assertEqual(arm_of({"acsrNm": "북측 접근로"}), "N")
        self.assertEqual(arm_of({"acsrNm": "굴포로사거리", "crsrdNm": "굴포로4R-남(북향)"}), "S")
        with self.assertRaises(ValueError):
            arm_of({"acsrNm": "북측 접근로", "crsrdNm": "굴포로4R-남(북향)"})

    def test_three_wednesdays_share_the_same_eleven_timestamps(self):
        from .congestion import observations, window
        days = dict(observations())
        keys = ("20260909", "20260916", "20260923")
        samples = [{t for t in days[d] if 1020 <= t < 1110} for d in keys]
        self.assertEqual(len(samples[0]), 11)
        self.assertEqual(samples[0], samples[1])
        self.assertEqual(samples[1], samples[2])
        before1, before2, peak = [window(days[d], 1020)[0] for d in keys]
        self.assertAlmostEqual(peak, 270.387, places=3)
        self.assertAlmostEqual(100*(2*peak/(before1+before2)-1), 20.25, places=2)
