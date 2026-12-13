"""Fit boundary OD and shortest-path counts to time-binned turning counts.
Regenerate all seven Bucheon cases using the bundled observations (NumPy and SciPy).
"""

import argparse
import csv
import random
from collections import defaultdict, deque, Counter
from pathlib import Path
import numpy as np
from scipy import sparse
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parent
OPP = dict(zip("NESW", "SWNE"))
ENTROPY_WEIGHT = 0.1


def read(file):
    with file.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def write(file, fields, rows):
    with file.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(fields.split())
        w.writerows(rows)


def catalogue(moves, neighbor):
    """Enumerate all minimum-hop, loop-free paths per boundary OD pair."""
    turns = defaultdict(list)
    for j, h, o in moves:
        turns[j, h].append(o)
    groups = defaultdict(list)
    for start in sorted(turns):
        j, h = start
        if (j, OPP[h]) in neighbor:
            continue
        origin = j + "." + OPP[h]
        parents = defaultdict(list)
        distance = {start: 0}
        q = deque([start])
        ends = defaultdict(list)
        while q:
            state = q.popleft()
            j, h = state
            for out in sorted(turns[state]):
                step = (j, h, out)
                nxt = neighbor.get((j, out))
                if nxt is None:
                    dest = j + "." + out
                    if dest != origin:
                        ends[dest].append((state, step))
                    continue
                following = (nxt, out)
                dist = distance[state] + 1
                if following not in distance:
                    distance[following] = dist
                    q.append(following)
                if distance[following] == dist:
                    parents[following].append((state, step))

        def prefixes(state):
            if state == start:
                yield ()
                return
            for prev, step in parents[state]:
                for seq in prefixes(prev):
                    yield seq + (step,)

        for dest, endings in sorted(ends.items()):
            best = min(distance[state] for state, _ in endings)
            for state, last in endings:
                if distance[state] != best:
                    continue
                for pre in prefixes(state):
                    path = pre + (last,)
                    if len({m[0] for m in path}) == len(path):
                        groups[origin, dest].append(path)
    return groups


def fit(A, q, group, vol, y):
    """Fit route counts and round while preserving each entrance volume."""
    # A column counts every junction movement in one full route.
    # Conditional entropy regularizes otherwise unidentified splits.
    w = np.maximum(y, 5)
    starts = np.r_[0, np.flatnonzero(np.diff(group)) + 1]
    logq = np.log(q)

    def evaluate(h, allocation=False):
        z = logq - (A.T @ h) / ENTROPY_WEIGHT
        maximum = np.maximum.reduceat(z, starts)
        ez = np.exp(z - maximum[group])
        denom = np.add.reduceat(ez, starts)
        x = vol[group] * ez / denom[group]
        if allocation:
            return x
        value = ENTROPY_WEIGHT * (vol @ (np.log(denom) + maximum)) + y @ h + 0.5 * (w @ (h * h))
        return value, y + w * h - A @ x

    sol = minimize(
        evaluate,
        np.zeros(len(y)),
        jac=True,
        method="L-BFGS-B",
        options={"ftol": 1e-13, "gtol": 1e-6, "maxiter": 4000, "maxls": 60},
    )
    if not sol.success:
        raise RuntimeError(sol.message)
    x = evaluate(sol.x, True)
    counts = np.floor(x).astype(int)
    for group_id, begin in enumerate(starts):
        end = starts[group_id + 1] if group_id + 1 < len(starts) else len(x)
        remaining = int(vol[group_id] - counts[begin:end].sum())
        assert 0 <= remaining <= end - begin
        order = np.argsort(-(x - counts)[begin:end], kind="stable")[:remaining]
        counts[begin + order] += 1
    return counts


def run(output, seed, *, movements=None):
    folder = ROOT
    (output / "cases").mkdir(parents=True, exist_ok=True)
    (output / "checks").mkdir(parents=True, exist_ok=True)
    raw = read(movements if movements is not None else folder / "raw/movements.csv")
    bins = defaultdict(dict)
    neighbor = {}
    for e in read(folder / "map/edges.csv"):
        a, b, h = e["start"], e["end"], e["grid_heading"]
        neighbor[a, h] = b
        neighbor[b, OPP[h]] = a
    for r in raw:
        key = (r["case"], int(r["start_s"]), int(r["bin_seconds"]))
        move = (r["junction"], r["in_heading"], r["out_heading"])
        if move in bins[key]:
            raise ValueError(f"Duplicate observation: {key} {move}")
        bins[key][move] = int(r["observed"])
    rows = sorted(set.union(*(set(b) for b in bins.values())))
    if not all(set(b) == set(rows) for b in bins.values()):
        raise ValueError("Incomplete movement observations")
    # Retain published zero cells in fit. Only use movements with positive support in at least one time bin.
    active = [m for m in rows if any(b[m] > 0 for b in bins.values())]
    od = catalogue(active, neighbor)
    row_idx = {m: i for i, m in enumerate(rows)}
    trips = [(s, d, path) for (s, d), paths in sorted(od.items()) for path in paths]
    if not trips:
        raise ValueError("No reachable OD")
    group_names = sorted({t[0] for t in trips})
    idx = {n: i for i, n in enumerate(group_names)}
    group = np.array([idx[s] for s, d, path in trips])
    counts_by_od = Counter((s, d) for s, d, path in trips)
    destinations = Counter(s for s, d in counts_by_od)
    q = np.array([1 / (destinations[s] * counts_by_od[s, d]) for s, d, path in trips])
    ii = []
    jj = []
    for i, (s, d, path) in enumerate(trips):
        ii.extend(row_idx[m] for m in path)
        jj.extend([i] * len(path))
    A = sparse.csc_matrix((np.ones(len(ii)), (ii, jj)), shape=(len(rows), len(trips)))
    ports = [(j, OPP[h]) not in neighbor for j, h, o in rows]
    od_output = []
    flow_output = []
    check = []
    summary = []
    all_cars = defaultdict(list)
    rng = random.Random(seed)
    for (case, t0, duration), obs in sorted(bins.items()):
        entry = Counter()
        for (j, h, o), v in obs.items():
            if (j, OPP[h]) not in neighbor:
                entry[j + "." + OPP[h]] += v
        if any(v > 0 and k not in idx for k, v in entry.items()):
            raise ValueError(f"Unreachable entrance in {case} at {t0}")
        vol = np.array([entry[g] for g in group_names])
        y = np.array([obs[r] for r in rows])
        x = fit(A, q, group, vol, y)
        assigned = (A @ x).astype(int)
        assert x.sum() == vol.sum()
        queues = defaultdict(list)
        paths = defaultdict(list)
        for (s, d, path), n in zip(trips, x.tolist()):
            if not n:
                continue
            queues[s].extend([d] * n)
            paths[s, d].extend([path] * n)
            flow_output.append((case, t0, s, d, ">".join(m[0] for m in path), n))
        for (s, d), p in sorted(paths.items()):
            od_output.append((case, t0, s, d, len(p)))
            rng.shuffle(p)
        for s, dests in sorted(queues.items()):
            assert len(dests) == entry[s]
            rng.shuffle(dests)
            for d in dests:
                path = paths[s, d].pop()
                node_path = ">".join([f"in.{s}", *(m[0] for m in path), f"out.{d}"])
                all_cars[case].append(
                    (
                        t0 + rng.randrange(duration),
                        "in." + s,
                        "out." + d,
                        node_path,
                        "|".join("/".join(m) for m in path),
                    )
                )
        for is_entry, m, n, k in zip(ports, rows, y, assigned):
            check.append((case, t0, *m, int(is_entry), n, k, k - n))
        internal = np.invert(ports)
        wape = float(np.abs(assigned[internal] - y[internal]).sum() / y[internal].sum())
        summary.append(
            (
                case,
                t0,
                duration,
                len(group_names),
                len(od),
                len(trips),
                int(vol.sum()),
                int(y.sum()),
                round(wape, 5),
            )
        )
    for case, records in all_cars.items():
        records.sort(key=lambda r: r[0])
        write(
            output / "cases" / f"{case}.csv",
            "vehicle_id t s d path movements",
            ((f"{case}-{i:05d}", *car) for i, car in enumerate(records, 1)),
        )
    write(output / "od.csv", "case start_s entry_port exit_port estimated_vehicles", od_output)
    write(
        output / "route_flows.csv",
        "case start_s entry_port exit_port junction_path estimated_vehicles",
        flow_output,
    )
    write(
        output / "checks/fit.csv",
        "case start_s junction in_heading out_heading boundary_entry observed generated_cohort error",
        check,
    )
    write(
        output / "checks/summary.csv",
        "case start_s bin_seconds entry_ports eligible_od_pairs candidate_paths cars measured_passages internal_wape",
        summary,
    )
    print(
        "Bucheon",
        len(rows),
        "movement cells",
        len(trips),
        "paths",
        sum(len(v) for v in all_cars.values()),
        "vehicles",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=20261130)
    parser.add_argument(
        "--out", type=Path, default=ROOT, help="output directory (default: the bundled Bucheon cases)"
    )
    args = parser.parse_args()
    run(args.out, args.seed)
