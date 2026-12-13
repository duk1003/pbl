"""Build the 17:00–18:30 control, or fit a new BCITS 30-minute observation window."""
import argparse
from datetime import datetime, timedelta
from pathlib import Path

from .observations import ROOT, SITES, read, site_of, arm_of

DIRECTIONS = "NESW"
FIELDS = ("leftTrfQnty", "straightTrfQnty", "rightTrfQnty")
MONDAY = datetime(2026, 11, 30, 17)
TARGET = datetime(2026, 9, 23, 17)
HALF = timedelta(minutes=30)


def totals(rows, start, interval, n):
    """Require all 24 approaches in each bin. Do not add vehicle subtypes twice."""
    times = {start + i * interval for i in range(n)}
    result = {}
    for r in rows:
        t = datetime.fromisoformat(r["totDtm"])
        if r["vhclTyp"] != "전체" or not start <= t < start + n * interval:
            continue
        if t not in times:
            raise ValueError(f"Unexpected aggregation interval: {t}")
        key = t, site_of(r), arm_of(r)
        if key in result:
            raise ValueError(f"Duplicate approach {key}")
        values = tuple(int(r[k]) for k in FIELDS)
        if min(values) < 0:
            raise ValueError(f"Negative count {key}")
        result[key] = values
    missing = {(t, j, a) for t in times for j in SITES for a in DIRECTIONS} - result.keys()
    if missing:
        raise ValueError(f"Missing {len(missing)} approaches, e.g. {min(missing)}")
    return result


def control_counts():
    short = read(ROOT / "raw/turn_counts_30min.csv")
    hourly = read(ROOT / "raw/hourly_approaches_2days.csv")
    half = totals(short, MONDAY + HALF, HALF, 3)
    whole = totals(hourly, MONDAY, 2 * HALF, 2)
    # All 72 movements at 18:00 must agree between the two published resolutions.
    for (t, j, a), values in whole.items():
        other = half[t + HALF, j, a]
        diff = tuple(v - u for v, u in zip(values, other))
        if min(diff) < 0 or (t, j, a) in half and diff != half[t, j, a]:
            raise ValueError(f"Inconsistent hourly and half-hour volumes: {t} {j} {a}")
        half[t, j, a] = diff
    return {key: v for key, v in half.items() if key[0] < MONDAY + 3 * HALF}


def movement_rows(counts, start, case):
    for (t, site, arm), values in sorted(counts.items()):
        heading = DIRECTIONS[(DIRECTIONS.index(arm) + 2) % 4]
        for turn, count in zip((-1, 0, 1), values):
            out = DIRECTIONS[(DIRECTIONS.index(heading) + turn) % 4]
            yield (case, int((t - start).total_seconds()), 1800, site, heading, out, count)


def build(out, inputs=(), seed=20261130):
    from bucheon import generate

    if inputs:
        start, case = TARGET, "sep23_bcits_turns"
        counts = totals(read(*inputs), start, HALF, 3)
    else:
        start, case = MONDAY, "mon_1700"
        counts = control_counts()
    if out.resolve() == ROOT or (out / "cases").is_dir() and any(
            p.stem != case for p in (out / "cases").glob("*.csv")):
        raise ValueError("Use a separate directory for each case")
    out.mkdir(parents=True, exist_ok=True)
    movements = out / "movements.csv"
    generate.write(movements, "case start_s bin_seconds junction in_heading out_heading observed",
                   movement_rows(counts, start, case))
    generate.run(out, seed, movements=movements)
    return out / "cases" / (case + ".csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--turns", nargs="+", type=Path, help="BCITS 30-minute CSV/JSON for Sep 23")
    parser.add_argument("--out", type=Path, required=True, help="dedicated output directory")
    parser.add_argument("--seed", type=int, default=20261130)
    args = parser.parse_args()
    print(build(args.out, args.turns, args.seed))
