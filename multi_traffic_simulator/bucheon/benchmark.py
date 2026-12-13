"""Evaluate the five signal benchmarks, run a full-day case, or export a scenario."""
import argparse
import csv
import gzip
import json
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean, median

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from geo_engine.simulator import load_scenario

TIMES = {"mon_am": "08:00", "mon_noon": "12:00", "mon_pm": "18:00",
         "mon_night": "22:00", "sun_am": "08:00"}
LONG_CASES = {"mon_04_24": "04:00", "sun_24h": "00:00"}
WINDOW = 5400


def scenario_for(case, source=None):
    path = HERE.parent / "map_road_importer/extracted/bucheon_map.json"
    scenario = json.loads(path.read_text(encoding="utf-8"))
    scenario.pop("demand_presets")
    scenario["control"]["start_time"] = (TIMES | LONG_CASES)[case]
    vehicles = []
    source = source or HERE / "cases" / f"{case}.csv"
    opener = gzip.open if source.suffix == ".gz" else open
    with opener(source, "rt", encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            entry, *nodes, exit_port = r["path"].split(">")
            if (not nodes or not entry.startswith("in." + nodes[0] + ".")
                    or not exit_port.startswith("out." + nodes[-1] + ".")):
                raise ValueError(f"Invalid boundary path for {r['vehicle_id']}")
            edges = ["-".join(sorted((a, b))) + (":forward" if a < b else ":backward")
                     for a, b in zip(nodes, nodes[1:])]
            vehicles.append(dict(id=r["vehicle_id"], spawn_time=float(r["t"]), start=entry[3:],
                                 destination=exit_port[4:], path=edges))
    scenario["vehicles"] = vehicles
    return scenario


def benchmark(case, scenario, observed):
    sim = load_scenario(scenario)
    if case in LONG_CASES:
        # The signal reference contains only the five 90-minute observation windows.
        hours = 24 - int(LONG_CASES[case][:2])
        for _ in range(hours * 3600):
            sim.step()
        arrived = len(sim.arrivals)
        summary = sim.run(10000)
        return dict(case=case, vehicles=sim.total, window_hours=hours,
                    arrived_by_midnight=arrived, remaining_at_midnight=sim.total-arrived,
                    arrived_after_drain=summary["arrived"], complete=summary["complete"],
                    mean_completed_delay_s=summary["mean_delay"])
    phase_starts = defaultdict(list)
    previous = {}
    for tick in range(WINDOW):
        phases = sim.step()["phases"]
        for site, phase in phases.items():
            if tick and phase != previous[site] and phase < len(observed[site]["gaps"]):
                phase_starts[site].append((phase, tick))
        previous = phases
    arrived = len(sim.arrivals)
    summary = sim.run(10000)
    sites = {}
    gap_errors = []
    cycle_errors = []
    for site, target in observed.items():
        marks = phase_starts[site]
        gaps = defaultdict(list)
        starts = [time for stage, time in marks if stage == 0]
        periods = [b - a for a, b in zip(starts, starts[1:])]
        for (stage, a), (next_stage, b) in zip(marks, marks[1:]):
            if next_stage != (stage + 1) % len(target["gaps"]):
                raise ValueError(f"Out-of-order phase in {site}")
            gaps[stage].append(b - a)
        fitted = [median(gaps[i]) for i in range(len(target["gaps"]))]
        gap_errors.extend(abs(x - y) for x, y in zip(fitted, target["gaps"]))
        cycle_errors.append(abs(median(periods) - target["cycle"]))
        sites[site] = dict(cycle_median_s=median(periods), cycles=len(periods), marker_gaps_s=fitted,
                           observed_marker_gaps_s=target["gaps"])
    return dict(case=case, vehicles=sim.total, arrived_by_90min=arrived,
                remaining_at_90min=sim.total-arrived, arrived_after_drain=summary["arrived"],
                mean_completed_delay_s=summary["mean_delay"], cycle_mae_s=mean(cycle_errors),
                marker_gap_mae_s=mean(gap_errors), sites=sites)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=TIMES | LONG_CASES,
                        help="default: evaluate the five 90-minute signal benchmarks")
    parser.add_argument("--csv", type=Path, help="use a different t/path vehicle input with --case")
    parser.add_argument("--export", type=Path, help="write simulator scenario JSON for --case")
    args = parser.parse_args()
    if (args.csv or args.export) and not args.case:
        parser.error("--csv and --export require --case")
    if args.export:
        scenario = scenario_for(args.case, args.csv)
        load_scenario(scenario)
        args.export.write_text(json.dumps(scenario, ensure_ascii=False) + "\n", encoding="utf-8")
        return
    observed = defaultdict(dict)
    with (HERE / "observed_timings.csv").open(encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            observed[r["case"]][r["site"]] = {"cycle": float(r["cycle_median_s"]),
                                               "gaps": list(map(float, r["marker_gap_median_s"].split()))}
    results = []
    for case in ([args.case] if args.case else TIMES):
        scenario = scenario_for(case, args.csv)
        results.append(benchmark(case, scenario, observed[case]))
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
