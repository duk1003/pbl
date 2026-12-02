"""Traffic signal planning. Run scheduler.py --help for standalone use."""
import argparse
import json
import socket
import webbrowser
from collections import defaultdict
from contextlib import closing
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import signal_patterns
from lane_queues import (DEFAULT_LANE_COUNTS, LANE_TYPES, OUTBOUND, TURNS, assign_shared_lanes,
                         include_right_grants, lane_number, planning_queues, right_turn_directions)


def fifo(candidates, delay):
    return candidates[0]


def greedy(candidates, delay):
    # Candidate order breaks ties by arrival order, just as FIFO does.
    return min(candidates, key=delay)


# Each policy selects one (direction, lane, vehicle ID) from the lane heads.
POLICIES = {"fifo": fifo, "greedy": greedy}
ALGORITHMS = (*POLICIES, signal_patterns.ROUND_ROBIN, "dp", signal_patterns.SHARED_DP)
DP_STATE_LIMIT = 200_000
DEFAULT_PORT = 8765
TURN_SIGNALS = {
    ("L",): "GL", ("S",): "G", ("L", "S"): "GL",
}


def optimal_schedule(timeline, cross, lane_counts=DEFAULT_LANE_COUNTS, *, independent_right_turns=False):
    queues, right_grants = planning_queues(timeline, lane_counts, independent_right_turns)

    # Opposing straight lanes or lanes from one approach can move together.
    allowed = [((2, ("S",)), (3, ("S",)))]
    if cross:
        allowed.insert(0, ((0, ("S",)), (1, ("S",))))
        allowed.extend(((direction, ("L", "S")),) for direction in range(4))
    goal = queues.goal
    start = (0,) * len(goal)
    if goal == start:
        return include_right_grants({"phases": [["R"] * 4], "grants": [[]]}, right_grants)

    costs = {start: 0}
    parents = []
    state_count = 0
    best_cost = float("inf")
    best_step = None
    for step in range(1, 10001):
        arrived = queues.arrived_at(step)
        arrival_count = sum(arrived)

        next_costs, previous = {}, {}
        for served, cost in costs.items():
            if cost >= best_cost:
                continue
            protected = dict.fromkeys(
                tuple(move for direction, permissions in phase
                      for move in queues.protected_moves(direction, permissions, served, arrived))
                for phase in allowed)
            if any(served[lane] < arrived[lane] for lane in queues.right.values()):
                protected[()] = None  # An all-red phase still allows unopposed right turns.
            waiting = arrival_count - sum(served)
            for candidate in protected:
                moves = list(candidate)
                queues.add_right_turns(moves, served, arrived)
                if not moves and waiting:
                    continue  # With no switching cost, serving a waiting vehicle cannot hurt.
                counts = list(served)
                for lane, end in moves:
                    counts[lane] = end
                state = tuple(counts)
                total_cost = cost + arrival_count - sum(counts)
                if total_cost >= best_cost or total_cost >= next_costs.get(state, float("inf")):
                    continue
                if state == goal:
                    best_cost, best_step = total_cost, step
                else:
                    next_costs[state] = total_cost
                previous[state] = (served, moves)

        parents.append(previous)
        state_count += len(previous)
        if state_count > DP_STATE_LIMIT:
            raise ValueError("DP 상태 수 한도를 초과했습니다. 진입 기록을 줄여 다시 시도하세요.")
        costs = next_costs
        if not costs:
            break

    if best_step is None:
        raise ValueError("Schedule exceeds 10000 steps")

    schedule = {"phases": [], "grants": []}
    state = goal
    for index in range(best_step - 1, -1, -1):
        served, moves = parents[index][state]
        lights = ["R"] * 4
        moves_by_direction = defaultdict(set)
        for lane, _ in moves:
            turn = queues.entries[lane][served[lane]][2]
            if turn != "R":
                moves_by_direction[queues.directions[lane]].add(turn)
        for direction, turns in moves_by_direction.items():
            lights[direction] = TURN_SIGNALS[tuple(sorted(turns))]
        schedule["phases"].append(lights)
        schedule["grants"].append(queues.grant_ids(moves, served))
        state = served
    for steps in schedule.values():
        steps.reverse()
    return include_right_grants(schedule, right_grants)


def destination(position, road_count, vehicle):
    direction, turn = vehicle[:2]
    out = OUTBOUND[turn][direction]
    dest = position + 1 if out == 2 else position - 1 if out == 3 else -1
    return out, dest if 0 <= dest < road_count else None


def lane_counts_for(scenario, roads, default=DEFAULT_LANE_COUNTS):
    if "lane_counts" not in scenario:
        return default
    if len(roads) != 1 or roads[0]["type"] != "cross":
        raise ValueError("차로 수 설정은 단일 사거리에서 사용할 수 있습니다.")
    rule = scenario["lane_counts"]
    if (not isinstance(rule, dict) or not set(TURNS) <= set(rule) <= set(LANE_TYPES)
            or any(type(count) is not int or not 0 <= count <= 2**53 - 1 for count in rule.values())
            or not any(rule.values())):
        raise ValueError("각 차로 수를 0 이상의 정수로 입력하고 한 차로 이상을 남겨 주세요.")
    return tuple(rule.get(lane, 0) for lane in LANE_TYPES)


def generate(scenario, algorithm="fifo", seed=None):
    if algorithm not in ALGORITHMS:
        raise ValueError(f"Unknown scheduling algorithm: {algorithm}")
    roads = scenario["nodes"]
    if not isinstance(roads, list) or not roads:
        raise ValueError("Expected at least one road")
    shared_dp = algorithm == signal_patterns.SHARED_DP
    lane_counts = lane_counts_for(scenario, roads, (1, 1, 1, 1) if shared_dp else DEFAULT_LANE_COUNTS)
    settings = scenario.get("signal_control", {})
    if not isinstance(settings, dict):
        raise ValueError("신호 제어 설정은 JSON 객체여야 합니다.")
    use_patterns = settings.get("mode") != "legacy" and ("signal_control" in scenario or shared_dp)
    single_cross = len(roads) == 1 and roads[0]["type"] == "cross"
    if shared_dp and not single_cross:
        raise ValueError("공용 차로 DP는 단일 사거리에서 사용할 수 있습니다.")
    if use_patterns and not single_cross:
        raise ValueError("패턴 제어는 단일 사거리를 사용하세요.")
    right_turns = settings.get("right_turns", "yield")
    if right_turns not in ("yield", "independent"):
        raise ValueError("우회전 방식은 yield 또는 independent로 입력하세요.")
    independent_right_turns = shared_dp or right_turns == "independent"
    if algorithm == "dp" and len(roads) != 1:
        raise ValueError("DP는 신호 지점이 하나일 때만 사용할 수 있습니다.")
    arrivals, waiting, schedules, assignments = [], [], [], []
    ids = set()
    for road in roads:
        kind = road["type"]
        if kind not in ("line", "cross"):
            raise ValueError("Unknown road type")
        timeline = defaultdict(list)
        for row in road["arrivals"]:
            step, direction, turn, car = row["step"], row["direction"], row.get("turn", "S"), row["id"]
            preference = row.get("lane")
            if (type(step) is not int or not 1 <= step <= 10000 or
                    direction not in ("N","S","E","W") or turn not in TURNS or
                    not isinstance(car, str) or not car or car in ids or
                    (kind == "line" and (direction not in ("E","W") or turn != "S"))):
                raise ValueError(f"Invalid arrival: {row}")
            can_share = turn in ("L", "S") and lane_counts[3] > 0
            dedicated = lane_counts[TURNS.index(turn)]
            if preference == "LS" and not can_share:
                raise ValueError(f"차량 {car}는 직진·좌회전 공용 차로(LS)를 사용할 수 없습니다.")
            if preference not in (None, "LS") and (preference != turn or not dedicated):
                raise ValueError(f"차량 {car}는 지정한 전용 차로를 사용할 수 없습니다.")
            if not dedicated and not can_share:
                raise ValueError(f"차량 {car}에 필요한 {turn} 차로가 없습니다.")
            ids.add(car)
            timeline[step].append(("NSEW".index(direction), turn, car, preference))
        assigned = assign_shared_lanes(timeline, lane_counts)
        assignments.append({"shared_lanes": assigned} if assigned else {})
        arrivals.append(timeline)
        waiting.append([])
        schedules.append({"phases": [], "grants": [], **assignments[-1]})

    if use_patterns:
        node = signal_patterns.plan(arrivals[0], settings, algorithm, lane_counts=lane_counts)
        node.update(assignments[0])
        return {"algorithm": algorithm, "seed": None, "nodes": [node]}
    if algorithm == "dp" or shared_dp:
        node = optimal_schedule(arrivals[0], roads[0]["type"] == "cross", lane_counts,
                                independent_right_turns=independent_right_turns)
        node.update(assignments[0])
        return {"algorithm": algorithm, "seed": None, "nodes": [node]}

    choose = POLICIES.get(algorithm)
    remaining = len(ids)
    for step in range(1, 10001):
        for k, queue in enumerate(waiting):
            queue.extend(arrivals[k].get(step, ()))
        if algorithm == "greedy":
            # Legacy multi-road inputs have one lane per movement. Each vehicle
            # projected at the next junction adds to the estimated transfer cost.
            next_load = [max(0, len(queue) - 1) + len(arrivals[k].get(step + 1, ()))
                         for k, queue in enumerate(waiting)]

        transfers = []
        for k, queue in enumerate(waiting):
            lights = ["R"] * 4
            lanes, right_lanes = {}, {}
            for vehicle in queue:
                direction, turn, _, slot = vehicle
                if turn == "R":
                    right_lanes.setdefault(direction, []).append(vehicle)
                else:
                    lanes.setdefault((direction, lane_number(turn, slot)), []).append(vehicle)
            selected = []
            direction, permitted = None, ()
            if algorithm == signal_patterns.ROUND_ROBIN:
                cross = roads[k]["type"] == "cross"
                order = signal_patterns.FIXED_DIRECTIONS if cross else signal_patterns.FIXED_DIRECTIONS[:2]
                direction = order[(step - 1) % len(order)]
                permitted = ("L", "S") if cross else ("S",)
                lights[direction] = "B" if cross else "G"
            elif lanes:
                def delay(vehicle):
                    _, dest = destination(k, len(roads), vehicle)
                    return 0 if dest is None else next_load[dest]

                vehicle = choose([lane[0] for lane in lanes.values()], delay)
                direction, turn = vehicle[:2]
                permitted = (turn,)
                lights[direction] = TURN_SIGNALS[permitted]
            for (approach, number), vehicles in lanes.items():
                if approach == direction and vehicles[0][1] in permitted:
                    capacity = lane_counts[number] if number < len(TURNS) else 1
                    selected.extend(vehicles[:capacity])
            occupied = set() if independent_right_turns else {OUTBOUND[turn][approach] for approach, turn, *_ in selected}
            for direction in right_turn_directions(right_lanes, occupied):
                selected.extend(right_lanes[direction][:lane_counts[2]])

            grants = []
            for vehicle in selected:
                queue.remove(vehicle)
                grant = vehicle[2]
                grants.append(grant)
                out, dest = destination(k, len(roads), vehicle)
                if dest is not None:
                    transfers.append((dest, (out ^ 1, "S", grant, None)))
                    if algorithm == "greedy":
                        next_load[dest] += 1
                else:
                    remaining -= 1
            schedules[k]["phases"].append(lights)
            schedules[k]["grants"].append(grants if len(grants) > 1 else next(iter(grants), None))
        for dest, vehicle in transfers:
            waiting[dest].append(vehicle)
        if not remaining:
            return {"algorithm": algorithm, "seed": None, "nodes": schedules}
    raise ValueError("Schedule exceeds 10000 steps")


class SimulatorServer(ThreadingHTTPServer):
    allow_reuse_address = not hasattr(socket, "SO_EXCLUSIVEADDRUSE")

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Simulator(BaseHTTPRequestHandler):
    def reply(self, status, content_type, data):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path not in ("/", "/index.html"):
            return self.send_error(404)
        self.reply(200, "text/html; charset=utf-8", Path(__file__).with_name("index.html").read_bytes())

    def do_POST(self):
        if self.path != "/schedule":
            return self.send_error(404)
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 2_000_000:
                raise ValueError("Invalid request size")
            body = json.loads(self.rfile.read(size))
            result = generate(body["scenario"], body["algorithm"])
            self.reply(200, "application/json", json.dumps(result).encode())
        except (ValueError, TypeError, KeyError) as error:
            self.reply(400, "text/plain; charset=utf-8", str(error).encode())


def existing_simulator(port):
    try:
        with closing(HTTPConnection("127.0.0.1", port, timeout=1)) as connection:
            connection.request("GET", "/")
            response = connection.getresponse()
            return response.status == 200 and b'name="traffic-simulator" content="single"' in response.read(1024)
    except (OSError, HTTPException):
        return False


def show_url(port, open_browser):
    url = f"http://127.0.0.1:{port}/"
    print(url, flush=True)
    if open_browser and not webbrowser.open(url):
        print("브라우저 주소창에 위 주소를 붙여넣으세요.", flush=True)


def serve(port, open_browser=False):
    try:
        server = SimulatorServer(("127.0.0.1", port), Simulator)
    except OSError:
        if existing_simulator(port):
            print("단일 신호등 시뮬레이터가 이미 실행 중입니다.", flush=True)
            show_url(port, open_browser)
            return
        if not open_browser or port != DEFAULT_PORT:
            raise
        server = SimulatorServer(("127.0.0.1", 0), Simulator)
    with server:
        show_url(server.server_port, open_browser)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("algorithm", choices=[*ALGORITHMS, "serve"])
    parser.add_argument("scenario", nargs="?", type=Path)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="HTTP port in serve mode")
    parser.add_argument("--open", action="store_true", help="open the simulator in a browser in serve mode")
    args = parser.parse_args()
    if args.algorithm == "serve":
        try:
            serve(args.port, args.open)
        except KeyboardInterrupt:
            pass
        except OSError as error:
            parser.exit(1, f"Could not serve on port {args.port}: {error}\n"
                           "Stop the existing server or specify another port with --port.\n")
    else:
        if not args.scenario:
            parser.error("Provide a scenario JSON file")
        try:
            data = json.loads(args.scenario.read_text(encoding="utf-8-sig"))
            print(json.dumps(generate(data, args.algorithm), indent=2))
        except (ValueError, KeyError, TypeError, OSError) as error:
            parser.exit(1, f"{error}\n")
