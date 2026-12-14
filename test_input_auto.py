"""Generate reproducible multi-intersection test inputs and their scenario index."""

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path
from random import Random

from multi_traffic_simulator.geo_engine.simulator import load_scenario, point_id


ROOT = Path(__file__).resolve().parent
BUCHEON_CASES = ROOT / "multi_traffic_simulator" / "bucheon" / "cases"
DEFAULT_OUT = ROOT / "test_input_auto"
POLICIES = ("fifo", "greedy", "round_robin", "max_pressure", "dp_approx", "dp_exact", "dp_greedy", "bucheon_tod")
Point = tuple[int, int]


@dataclass(frozen=True)
class Route:
    start: str
    destination: str
    points: tuple[Point, ...]

    def vehicle(self, number, spawn_time):
        return {"id": f"V{number:04}", "start": self.start, "destination": self.destination,
                "path": [edge(a, b) for a, b in zip(self.points, self.points[1:])],
                "spawn_time": spawn_time}


def route(start, destination, *points):
    return Route(start, destination, points)


def edge(start, end):
    return f"{point_id(start)}->{point_id(end)}"


@dataclass(frozen=True)
class Network:
    id: str
    description: str
    rows: int
    cols: int
    points: tuple[Point, ...]
    routes: dict[str, tuple[Route, ...]]
    bottlenecks: tuple[tuple[Point, Point], ...]

    def scenario(self, pedestrians, restriction):
        data = {"rows": self.rows, "cols": self.cols, "layout": [list(p) for p in self.points],
                "time_step": 1, "lane_counts": {"L": 1, "S": 1, "R": 1, "LS": 0},
                "lane_capacity": [5, 7, 4], "pedestrians": pedestrians}
        if restriction:
            data["edge_capacities"] = {edge(*link): [2, 1, 2] for link in self.bottlenecks[:restriction]}
        if self.id == "bucheon_2x3":
            data["bucheon_sites"] = {point_id(point): site for point, site in zip(self.points, "ABCDEF")}
        return data


A, B, C, D, E, F = ((row, col) for row in range(2) for col in range(3))
P, Q, R = ((0, col) for col in range(3))
U, V, W, X, Y, Z = ((0, 0), (0, 1), (1, 0), (1, 1), (1, 2), (2, 1))

NETWORKS = (
    Network("bucheon_2x3", "부천 A–F 여섯 교차로의 연결 관계를 단순화한 2×3 격자입니다. 위쪽은 도약로, 아래쪽은 계남로에 대응합니다.",
            2, 3, (A, B, C, D, E, F), {
                "main": (route("W0", "E0", A, B, C), route("W1", "E1", D, E, F)),
                "reverse": (route("E0", "W0", C, B, A), route("E1", "W1", F, E, D)),
                "cross": (route("N1", "S1", B, E), route("S0", "N0", D, A)),
                "left": (route("N1", "E0", B, C), route("S1", "W1", E, D)),
                "merge": (route("N0", "E0", A, B, C), route("W1", "E0", D, E, B, C)),
                "detour": (route("W0", "E1", A, D, E, F), route("E0", "W1", C, B, E, D)),
            }, ((B, C), (D, E))),
    Network("arterial", "동서 간선도로를 따라 신호교차로 세 곳이 이어지고, 각 교차로에 남북 생활도로가 접속하는 구조입니다.",
            1, 3, (P, Q, R), {
                "main": (route("W0", "E0", P, Q, R),),
                "reverse": (route("E0", "W0", R, Q, P),),
                "cross": (route("N1", "S1", Q), route("S2", "N2", R)),
                "left": (route("N1", "E0", Q, R), route("S1", "W0", Q, P)),
                "merge": (route("N0", "E0", P, Q, R), route("S0", "E0", P, Q, R)),
                "detour": (route("W0", "S2", P, Q, R), route("E0", "N0", R, Q, P)),
            }, ((Q, R), (Q, P))),
    Network("complex", "3×3 범위의 여섯 교차로로, 서쪽 순환로와 동쪽·남쪽 분기가 중앙 교차로에서 만납니다.",
            3, 3, (U, V, W, X, Y, Z), {
                "main": (route("W1", "E1", W, X, Y),),
                "reverse": (route("E1", "W1", Y, X, W),),
                "cross": (route("N1", "S1", V, X, Z), route("S1", "N1", Z, X, V)),
                "left": (route("N1", "E1", V, X, Y), route("S1", "W1", Z, X, W)),
                "merge": (route("N0", "E1", U, V, X, Y), route("W0", "E1", U, V, X, Y)),
                "detour": (route("W1", "E1", W, U, V, X, Y), route("E1", "W0", Y, X, V, U)),
            }, ((X, Y), (V, X))),
)


@dataclass(frozen=True)
class Wave:
    start: int
    stop: int
    weight: int
    streams: tuple[str, ...]


@dataclass(frozen=True)
class Profile:
    id: str
    situation: str
    counts: tuple[int, ...]
    waves: tuple[Wave, ...]
    max_steps: int
    restriction: int = 0
    pedestrians: bool = False


def wave(start, stop, weight, *streams):
    return Wave(start, stop, weight, streams)


ALL_STREAMS = ("main", "reverse", "cross", "left", "merge", "detour")
PROFILES = (
    Profile("minimal", "차량 두 대만 있는 기능 확인용입니다. 첫 차량은 간선으로, 두 번째는 3초에 측면도로로 들어옵니다. 정확한 DP의 작은 입력으로 사용합니다.",
            (2, 2, 2), (wave(0, 1, 1, "main"), wave(3, 4, 1, "cross")), 48),
    Profile("sparse", "한밤중처럼 차량이 2분 동안 드문드문 들어옵니다. 교차로를 비운 뒤에도 불필요하게 대기하는지 확인합니다.",
            (18, 12, 20), (wave(0, 120, 1, *ALL_STREAMS),), 240),
    Profile("balanced", "낮 시간의 배경 교통을 가정합니다. 동서 양방향, 남북 통과, 좌회전, 합류 수요가 2분 동안 비슷한 빈도로 발생합니다.",
            (108, 72, 120), (wave(0, 120, 1, *ALL_STREAMS),), 320),
    Profile("commute", "출근 방향 쏠림입니다. 같은 유입 창에서 약 80%가 동쪽으로 향하는 간선·합류 차량이고 나머지는 역방향과 남북 차량입니다.",
            (240, 160, 260), (wave(0, 120, 4, "main", "main", "merge"), wave(0, 120, 1, "reverse", "cross")), 420),
    Profile("changing_flow", "시차를 둔 교대 피크입니다. 처음 45초는 동쪽, 다음 45초는 서쪽, 마지막 45초는 남북 방향이 우세합니다.",
            (225, 150, 245), (wave(0, 45, 1, "main", "merge"), wave(45, 90, 1, "reverse"),
                              wave(90, 135, 1, "cross")), 420),
    Profile("platoons", "상류 신호에서 풀린 차량 무리를 가정합니다. 20초 간격의 다섯 번의 3초 유입에 동서 차량이 번갈아 몰립니다.",
            (200, 140, 220), tuple(wave(t, t + 3, 1, "main" if i % 2 == 0 else "reverse")
                                    for i, t in enumerate(range(0, 100, 20))), 360),
    Profile("left_turn", "주차장이나 진입로 주변처럼 좌회전 수요가 많습니다. 차량의 약 80%는 첫째 또는 중간 교차로에서 보호 좌회전이 필요한 경로를 사용합니다.",
            (150, 100, 165), (wave(0, 96, 4, "left"), wave(0, 96, 1, "main", "reverse", "cross")), 340),
    Profile("pedestrians", "학교 주변 하교 시간대를 가정합니다. 남북 통과와 좌회전 차량이 늘고, 양보에 따른 용량 변화를 볼 수 있도록 시뮬레이터의 가상 보행자를 켭니다.",
            (126, 84, 144), (wave(0, 120, 3, "cross", "left"), wave(30, 105, 2, "main", "merge")),
            360, pedestrians=True),
    Profile("bottleneck", "공사로 하류 연결로 한 곳의 직진 차로 저장 용량이 1대로 줄어든 경우입니다. 동쪽으로 향하는 간선과 합류 차량을 집중시켜 상류 대기열 전파를 관찰합니다.",
            (300, 210, 330), (wave(0, 120, 4, "main", "merge"), wave(0, 120, 1, "cross", "reverse")),
            480, restriction=1),
    Profile("pulse_recovery", "행사 종료 직후 15초 동안 전체 차량의 약 80%가 몰립니다. 이후 유입을 줄여 교통이 정상 수준으로 돌아오는 시간을 비교합니다.",
            (260, 175, 300), (wave(0, 20, 1, *ALL_STREAMS), wave(20, 35, 8, "main", "merge", "detour"),
                              wave(35, 115, 1, *ALL_STREAMS)), 480),
    Profile("extreme", "6개 교통 흐름에서 90초 동안 매우 많은 차량이 동시에 유입됩니다. 연결로 두 곳의 직진 저장 용량을 1대로 줄여 포화, 잔류 차량, 교착 여부를 관찰합니다.",
            (660, 450, 780), (wave(0, 90, 1, *ALL_STREAMS),), 600, restriction=2),
)

# The source CSVs contain synthetic vehicle records reconstructed from Bucheon count data.
BUCHEON_SAMPLES = (
    ("mon_night", "22:00", "월요일 야간 합성 입력의 처음 120초입니다. 밤 시간 수요의 실제 자료 기반 경로 비중을 비교합니다."),
    ("mon_am", "08:00", "월요일 오전 합성 입력의 처음 120초입니다. 출근 시간에 추정한 교차로별 회전 비중과 유입 시각을 사용합니다."),
    ("mon_pm", "18:00", "월요일 오후 합성 입력의 처음 120초입니다. 오전과 다른 출입구별 수요 및 회전 패턴을 비교합니다."),
)


def wave_counts(total, waves):
    denominator = sum(group.weight for group in waves)
    shares = [divmod(total * group.weight, denominator) for group in waves]
    counts = [whole for whole, _ in shares]
    order = sorted(range(len(shares)), key=lambda i: shares[i][1], reverse=True)
    for i in order[:total - sum(counts)]:
        counts[i] += 1
    return counts


def synthetic_scenario(network, profile, network_index, profile_index):
    seed = 20261213 + network_index * 100 + profile_index
    rng = Random(seed)
    counts = wave_counts(profile.counts[network_index], profile.waves)
    trips = []
    for group, count in zip(profile.waves, counts):
        routes = [candidate for stream in group.streams for candidate in network.routes[stream]]
        trips.extend((rng.randrange(group.start, group.stop), rng.choice(routes)) for _ in range(count))
    trips.sort(key=lambda item: item[0])
    data = network.scenario(profile.pedestrians, profile.restriction)
    data["vehicles"] = [candidate.vehicle(i, t) for i, (t, candidate) in enumerate(trips, 1)]
    data["test_case"] = {"id": f"{network.id}__{profile.id}", "situation": profile.situation,
                         "source": "synthetic", "seed": seed, "recommended_max_steps": profile.max_steps,
                         "windows": [{"start_s": g.start, "end_s_exclusive": g.stop, "vehicles": count,
                                      "streams": list(g.streams)} for g, count in zip(profile.waves, counts)]}
    return data


def bucheon_sample(case, clock, situation):
    filename = BUCHEON_CASES / f"{case}.csv"
    network = NETWORKS[0]
    points = dict(zip("ABCDEF", network.points))
    vehicles = []

    def port(label):
        _, site, side = label.split(".")
        row, col = points[site]
        index = col if side in ("N", "S") else row
        return f"{side}{index}"

    with filename.open(encoding="utf-8-sig", newline="") as source:
        for row in csv.DictReader(source):
            tick = int(row["t"])
            if tick >= 120:
                continue
            start, *sites, destination = row["path"].split(">")
            candidate = Route(port(start), port(destination), tuple(points[site] for site in sites))
            vehicle = candidate.vehicle(len(vehicles) + 1, tick)
            vehicle["id"] = row["vehicle_id"]
            vehicles.append(vehicle)
    data = network.scenario(False, 0)
    data["vehicles"] = sorted(vehicles, key=lambda v: v["spawn_time"])
    data["test_case"] = {"id": f"{network.id}__sample_{case}", "situation": situation,
                         "source": filename.relative_to(ROOT).as_posix(), "bucheon_start_time": clock,
                         "recommended_max_steps": 480}
    return data


def cases(case_id):
    for network_index, network in enumerate(NETWORKS):
        for profile_index, profile in enumerate(PROFILES):
            if case_id is None or case_id == f"{network.id}__{profile.id}":
                yield network, synthetic_scenario(network, profile, network_index, profile_index)
    for case, clock, situation in BUCHEON_SAMPLES:
        if case_id is None or case_id == f"bucheon_2x3__sample_{case}":
            yield NETWORKS[0], bucheon_sample(case, clock, situation)


def validate(data, expected):
    sim = load_scenario({key: value for key, value in data.items() if key != "control"})
    if not expected or sim.total != expected:
        raise ValueError(f"{data['test_case']['id']}: invalid vehicle count ({sim.total})")


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--case", help="export only the case ID from index.json")
    parser.add_argument("--policy", choices=POLICIES, help="export the selected case using this signal policy")
    args = parser.parse_args()
    if args.policy and not args.case:
        parser.error("--policy requires --case")

    inputs = list(cases(args.case))
    if not inputs:
        parser.error(f"unknown case: {args.case}")
    args.out.mkdir(parents=True, exist_ok=True)
    index = []
    for network, data in inputs:
        details = data["test_case"]
        filename = details["id"]
        details["network"] = network.description
        details["vehicles"] = len(data["vehicles"])
        details["last_spawn_s"] = max((v["spawn_time"] for v in data["vehicles"]), default=0)
        policy = args.policy or "max_pressure"
        if policy == "bucheon_tod":
            if network.id != "bucheon_2x3":
                parser.error("use bucheon_tod with a Bucheon case")
            data["control"] = {"policy": policy, "start_time": details.get("bucheon_start_time", "08:00")}
        else:
            data["control"] = {"policy": policy, "pattern": "combined_only", "first": 3}
        if policy == "dp_exact":
            data["control"]["dp_deadline"] = details["recommended_max_steps"]
        expected = sum(window["vehicles"] for window in details["windows"]) if "windows" in details else details["vehicles"]
        validate(data, expected)
        path = args.out / (filename + (f"--{policy}" if args.policy else "") + ".json")
        write_json(path, data)
        index.append({**details, "file": path.name})
    if not args.case:
        write_json(args.out / "index.json", index)
    print(f"{len(index)} scenario(s) written to {args.out.resolve()}")


if __name__ == "__main__":
    main()
