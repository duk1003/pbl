"""Compare BCITS observations in matching clock windows. Never fill in unknown timings."""
import argparse
from collections import defaultdict
import csv
from datetime import datetime, timedelta
import json
from pathlib import Path
from statistics import median
from zipfile import ZipFile

from .observations import ROOT, SITES, arm_of, read, site_of

HALF = timedelta(minutes=30)
MON = datetime(2026, 11, 30, 17)
SUN = datetime(2026, 11, 29, 17)
HOLIDAY = datetime(2026, 9, 23, 17)
TURNS = {"좌회전": "L", "직진": "T", "우회전": "R", "직좌": "LT", "직우": "TR"}


def archive_cycles(day):
    with ZipFile(ROOT / "signals/city_responses.zip") as z:
        return [r for site in SITES
                for r in json.loads(z.read(f"day_{day:%Y-%m-%d}_16_{site}_4.json"))["data"]]


def events(rows, start, phase):
    by_site = {s: defaultdict(set) for s in SITES}
    for r in rows:
        t = datetime.fromisoformat(r["totDtm"])
        if not start <= t < start + HALF * 3:
            continue
        if phase != ("prstNo" in r):
            raise ValueError("Unexpected queue data type")
        mark = int(r["prstNo"]) if phase else 1
        labels = by_site[site_of(r)][t, int(r["cyclNo"]), mark]
        if phase:
            labels.add(arm_of(r) + TURNS[r["drctNm"]])
    return by_site


def stats(data, start, phase):
    end = start + HALF
    times = sorted(event for event in data if start <= event[0] < end)
    if not times:
        return {}
    labels = defaultdict(set)
    for event in times:
        labels[event[2]].update(data[event])
    last = max(labels)
    if sorted(labels) != list(range(1, last + 1)):
        return {}
    gaps = defaultdict(list)
    for (t, i, a), (u, j, b) in zip(times, times[1:]):
        if b == a % last + 1 and j == i + int(b == 1):
            gaps[a].append(int((u - t).total_seconds()))
    # No interval spanning a missing event. Flag tiny samples separately.
    return {m: (" ".join(sorted(labels[m])) if phase else "", len(gaps[m]),
                median(gaps[m]) if len(gaps[m]) >= 3 else None) for m in labels}


def compare(cycles=(), phases=()):
    monday_phase = read(ROOT / "signals/phase_queue_raw.csv")
    for kind, mon, sun, target in (
        ("cycle", archive_cycles(MON), archive_cycles(SUN), cycles),
        ("phase_gap", monday_phase, [], phases),
    ):
        phase = kind == "phase_gap"
        records = [(events(rows, d, phase), d) for rows, d in
                   [(mon, MON), (sun, SUN), (target, HOLIDAY)]]
        for half in range(3):
            for s in SITES:
                base, weekend, holiday = [stats(ev[s], day + HALF * half, phase)
                                          for ev, day in records]
                for marker in sorted(set(base) | set(weekend) | set(holiday) | {1}):
                    row = dict(time_kst=(MON + HALF * half).strftime("%H:%M"), site=s,
                               kind=kind, marker=marker if phase else "")
                    for prefix, data in [("mon", base), ("sun", weekend), ("sep23", holiday)]:
                        labels, n, sec = data.get(marker, ("", 0, None))
                        row.update({prefix+"_labels": labels, prefix+"_n": n, prefix+"_median_s": sec})
                    for prefix, data in [("sun", weekend), ("sep23", holiday)]:
                        a, b = row["mon_median_s"], row[prefix+"_median_s"]
                        status = "insufficient"
                        difference = None
                        if a is not None and b is not None:
                            if phase and (set(data) != set(base) or
                                          any(data[i][0] != base[i][0] for i in base)):
                                status = "different_marker_support"
                            else:
                                difference = b - a
                                status = "compared"
                        row[prefix+"_minus_mon_s"] = difference
                        row[prefix+"_status"] = status
                    yield row


def save(path, rows):
    rows = list(rows)
    path.parent.mkdir(exist_ok=True, parents=True)
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cycles", nargs="+", type=Path, default=[])
    parser.add_argument("--phases", nargs="+", type=Path, default=[])
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    rows = list(compare(read(*args.cycles), read(*args.phases)))
    save(args.out, rows)
    for kind in ("cycle", "phase_gap"):
        valid = [r for r in rows if r["kind"] == kind and r["sep23_status"] == "compared"]
        print(kind, "comparable intervals vs Sep 23:", len(valid))
