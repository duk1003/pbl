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
