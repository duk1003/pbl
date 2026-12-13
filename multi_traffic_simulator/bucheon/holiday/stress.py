"""Paired sensitivity experiment with November cars and a modeled link slowdown.

Estimate one extra road traversal time from changes on the two most affected links.
This does not estimate holiday turning counts or infer a signal policy from speed.
"""
import argparse
import json
from pathlib import Path
from statistics import mean

from bucheon.benchmark import load_scenario, scenario_for
from .congestion import HERE, KM, LINKS, TARGET
from .observations import read, save


def scenario(cars, changes):
    case = scenario_for("mon_pm", cars)
    case["control"]["start_time"] = "17:00"
    case["map_name"] = "부천 6개 교차로 · 11월 30일 수요 · " + ("가상 통행 지연" if changes else "대조군")
    case["experiment"] = {"source_demand": "2026-11-30 17:00–18:30 KST",
                          "signal_plan": "November evening TOD estimate",
                          "added_link_seconds": changes, "holiday_turns_observed": False}
    base = {r["from_junction"] + r["to_junction"]: int(r["freeflow_s"]) for r in LINKS.values()}
    updated = set()
    for road in case["geographic"]["roads"]:
        start, end = road["from"], road["to"]
        for link, direction in [(start+end, "forward"), (end+start, "backward")]:
            if link in changes:
                road["estimated_speed_kph"][direction] *= base[link] / (base[link] + changes[link])
                updated.add(link)
    if updated != set(changes):
        raise ValueError("Missing link")
    return case


def evaluate(data):
    sim = load_scenario(data)
    segments, current = {}, {}
    for road in data["geographic"]["roads"]:
        link = road["from"] + road["to"]
        segments[road["id"] + ":forward"] = link
        segments[road["id"] + ":backward"] = link[::-1]
    times = {link: [[], [], []] for link in segments.values()}
    for tick in range(15400):
        event = sim.step()
        for car, edge in event["moved"]:
            if car in current:
                link, at = current.pop(car)
                times[link][at // 1800].append(tick - at)
            if edge in segments and tick < 5400:
                current[car] = segments[edge], tick
        if tick == 5399:
            left = sim.total - len(sim.arrivals)
        if tick >= 5399 and sim.complete:
            break
    if not sim.complete or current:
        raise RuntimeError("Run did not drain, refusing to report censored travel times")
    # Each link includes its downstream wait. Average over entrants within each half hour.
    seconds = {k: mean(mean(b) for b in bins) for k, bins in times.items()}
    trips = [float(v.arrived_at - v.entered_at) for v in sim.arrivals]
    return seconds, dict(cars=sim.total, remaining_90min=left, completed=len(trips),
                         mean_trip_s=round(mean(trips), 3),
                         network_s_km=round(sum(seconds.values()) / KM, 3))


def export(dest, data):
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")


def experiment(out, cars):
    observed = {r["link"]: float(r["change_vs_mon_s"]) for r in read(HERE / "links_1700.csv")
                if r["date"] == TARGET}
    focus = sorted(observed, key=observed.get, reverse=True)[:2]
    if len(observed) != 14 or min(observed[k] for k in focus) <= 0:
        raise ValueError("Need complete paired travel times and two slower links")
    control = scenario(cars, {})
    baseline, summary = evaluate(control)
    trials, scores = [], {}
    # Search a single parameter, not 14 independent fits.
    for extra in range(0, 91, 5):
        model = scenario(cars, {k: extra for k in focus}) if extra else control
        seconds, result = evaluate(model) if extra else (baseline, summary)
        delta = {k: seconds[k] - baseline[k] for k in observed}
        rmse = mean((delta[k] - observed[k])**2 for k in focus)**0.5
        scores[extra] = rmse, delta
        trials.append(dict(added_seconds=extra, **result, **{k+"_change_s": round(delta[k], 3) for k in focus},
                           focus_rmse_s=round(rmse, 3)))
    best = min(scores, key=lambda t: scores[t][0])
    change = scores[best][1]
    save(out / "sensitivity.csv", trials)
    save(out / "link_checks.csv", [dict(link=k, used_in_fit=int(k in focus),
          its_change_s=observed[k], simulated_change_s=round(change[k], 3),
          residual_s=round(change[k]-observed[k], 3)) for k in observed])
    export(out / "mon_1700.json", control)
    export(out / "sep23_speed_proxy.json", scenario(cars, {k: best for k in focus}))
    print("November cars, unchanged TOD. Fitted seconds:", best, "on", focus)
    print(trials[0], trials[best//5])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--cars", type=Path, default=HERE / "control/cases/mon_1700.csv")
    args = parser.parse_args()
    experiment(args.out, args.cars)
