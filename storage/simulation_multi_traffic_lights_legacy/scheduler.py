"""Traffic signal planning. Run scheduler.py --help for standalone use."""
import argparse
import json
import random
import socket
from collections import defaultdict, deque
from contextlib import closing
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from itertools import count
from pathlib import Path

import signal_patterns


def fifo(candidates, rng, delay):
    return candidates[0]


def random_lane(candidates, rng, delay):
    return rng.choice(candidates)


def greedy(candidates, rng, delay):
    # Candidate order breaks ties by arrival order, just as FIFO does.
    return min(candidates, key=delay)


# Each policy selects one (direction, lane, vehicle ID) from the lane heads.
POLICIES = {"fifo": fifo, "random": random_lane, "greedy": greedy}
ALGORITHMS = tuple(dict.fromkeys((*POLICIES, *signal_patterns.POLICIES, "dp")))
DP_STATE_LIMIT = 200_000


def optimal_schedule(timeline, cross):
    # Each direction has a left-turn lane followed by a straight lane.
    lanes = [[] for _ in range(8)]
    for step in sorted(timeline):
        for direction, turn, car in timeline[step]:
            lanes[2 * direction + (turn == "S")].append(car)

    # Opposing straight lanes can move together. A left turn can run with
    # straight traffic from its own approach while all other approaches stop.
    allowed = [(1, 3), (5, 7), (0, 1), (2, 3), (4, 5), (6, 7)] if cross else [(5, 7)]
    start = (0,) * len(lanes)
    goal = tuple(map(len, lanes))
    if goal == start:
        return {"phases": [["R"] * 4], "grants": [[]]}

    arrived = [0] * len(lanes)
    costs = {start: 0}
    parents = []
    state_count = 0
    best_cost = float("inf")
    best_step = None
    for step in range(1, 10001):
        for direction, turn, _ in timeline.get(step, ()):
            arrived[2 * direction + (turn == "S")] += 1

        next_costs, previous = {}, {}
        for served, cost in costs.items():
            if cost >= best_cost:
                continue
            available = [total > count for total, count in zip(arrived, served)]
            moves = dict.fromkeys(tuple(lane for lane in phase if available[lane]) for phase in allowed)
            waiting = sum(arrived) - sum(served)
            for move in moves:
                if not move and waiting:
                    continue  # With no switching cost, serving a waiting vehicle cannot hurt.
                counts = list(served)
                for lane in move:
                    counts[lane] += 1
                state = tuple(counts)
                total_cost = cost + waiting - len(move)
                if total_cost >= best_cost or total_cost >= next_costs.get(state, float("inf")):
                    continue
                if state == goal:
                    best_cost, best_step = total_cost, step
                else:
                    next_costs[state] = total_cost
                previous[state] = (served, move)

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
        served, move = parents[index][state]
        lights, grants = ["R"] * 4, []
        for lane in move:
            direction = lane // 2
            if lane % 2 == 0:
                lights[direction] = "GL"
            elif lights[direction] == "R":
                lights[direction] = "G"
            grants.append(lanes[lane][served[lane]])
        schedule["phases"].append(lights)
        schedule["grants"].append(grants)
        state = served
    for steps in schedule.values():
        steps.reverse()
    return schedule


def destination(position, road_count, vehicle):
    direction, turn, _ = vehicle
    out = (2, 3, 1, 0)[direction] if turn == "L" else direction ^ 1
    dest = position + 1 if out == 2 else position - 1 if out == 3 else -1
    return out, dest if 0 <= dest < road_count else None


def pattern_network(roads, arrivals, settings, algorithm, rng, remaining):
    block = signal_patterns.pattern_block(settings)
    left_capacity, straight_capacity = signal_patterns.lane_capacities(block)
    choose = signal_patterns.POLICIES[algorithm]
    schedules = [{"phases": [], "grants": []} for _ in roads]
    queues = [[[deque(), deque()] for _ in range(4)] for _ in roads]
    eligible = [range(4) if road["type"] == "cross" else range(2, 4) for road in roads]
    line_signals = {"G": "G", "B": "G", "L": "R", "R": "R"}
    directions = [None] * len(roads)
    order = count()
    if not remaining:
        return schedules

    for step in range(1, 10001):
        phase = (step - 1) % len(block)
        light = block[phase]
        transfers = []
        for k, lanes in enumerate(queues):
            for direction, turn, car in arrivals[k].get(step, ()):
                lanes[direction][turn == "S"].append((next(order), car))

            if phase == 0:
                options = []
                for direction in eligible[k]:
                    left, straight = lanes[direction]
                    oldest = min((lane[0][0] for lane in (left, straight) if lane),
                                 default=float("inf"))
                    capacity = min(len(left), left_capacity) + min(len(straight), straight_capacity)
                    options.append((direction, oldest, capacity))
                directions[k] = choose(options, rng)

            direction = directions[k]
            lights = ["R"] * 4
            lights[direction] = line_signals[light] if roads[k]["type"] == "line" else light
            grants = []
            for lane, (turn, permission) in enumerate((("L", "L"), ("S", "G"))):
                queue = lanes[direction][lane]
                if queue and light in (permission, "B"):
                    _, car = queue.popleft()
                    grants.append(car)
                    out, dest = destination(k, len(roads), (direction, turn, car))
                    if dest is None:
                        remaining -= 1
                    else:
                        transfers.append((dest, out ^ 1, car))
            schedules[k]["phases"].append(lights)
            schedules[k]["grants"].append(grants)

        # The next junction receives these vehicles before its next external arrivals.
        for dest, direction, car in transfers:
            queues[dest][direction][1].append((next(order), car))
        if remaining == 0:
            return schedules
    raise ValueError("10000단계 내에 모든 차량이 도로망에서 빠져나가지 못했습니다.")


def generate(scenario, algorithm="fifo", seed=None):
    if algorithm not in ALGORITHMS:
        raise ValueError(f"Unknown scheduling algorithm: {algorithm}")
    if seed is None and algorithm == "random":
        seed = random.SystemRandom().getrandbits(32)
    rng = random.Random(seed)
    roads = scenario["nodes"]
    if not isinstance(roads, list) or not roads:
        raise ValueError("Expected at least one road")
    use_patterns = "signal_control" in scenario
    if use_patterns:
        if algorithm != "dp" and algorithm not in signal_patterns.POLICIES:
            raise ValueError("패턴 제어에서 사용할 수 없는 알고리즘입니다.")
    elif algorithm != "dp" and algorithm not in POLICIES:
        raise ValueError("이 정책은 패턴 제어에서만 사용 가능합니다.")
    if algorithm == "dp" and len(roads) != 1:
        raise ValueError("DP는 신호 지점이 하나일 때만 사용할 수 있습니다.")
    if algorithm == "dp" and use_patterns and roads[0]["type"] != "cross":
        raise ValueError("패턴 제어의 DP는 단일 사거리에서 사용할 수 있습니다.")
    arrivals, waiting, schedules = [], [], []
    ids = set()
    for road in roads:
        kind = road["type"]
        if kind not in ("line", "cross"):
            raise ValueError("Unknown road type")
        timeline = defaultdict(list)
        for row in road["arrivals"]:
            step, direction, turn, car = row["step"], row["direction"], row.get("turn", "S"), row["id"]
            if (type(step) is not int or not 1 <= step <= 10000 or
                    direction not in ("N","S","E","W") or turn not in ("L","S") or
                    not isinstance(car, str) or not car or car in ids or
                    (kind == "line" and (direction not in ("E","W") or turn != "S"))):
                raise ValueError(f"Invalid arrival: {row}")
            ids.add(car)
            timeline[step].append(("NSEW".index(direction), turn, car))
        arrivals.append(timeline)
        waiting.append([])
        schedules.append({"phases": [], "grants": []})

    if use_patterns:
        settings = scenario["signal_control"]
        if len(roads) == 1 and roads[0]["type"] == "cross":
            schedules = [signal_patterns.plan(arrivals[0], settings, algorithm, seed)]
        else:
            schedules = pattern_network(roads, arrivals, settings, algorithm, rng, len(ids))
        return {"algorithm": algorithm, "seed": seed if algorithm == "random" else None, "nodes": schedules}
    if algorithm == "dp":
        node = optimal_schedule(arrivals[0], roads[0]["type"] == "cross")
        return {"algorithm": algorithm, "seed": None, "nodes": [node]}

    choose = POLICIES[algorithm]
    remaining = len(ids)
    for step in range(1, 10001):
        for k, queue in enumerate(waiting):
            queue.extend(arrivals[k].get(step, ()))
        if algorithm == "greedy":
            # One vehicle can pass per junction this step. For an incoming
            # transfer, each vehicle already projected to be at its next
            # junction adds one step to the estimated cost of serving it.
            next_load = [max(0, len(queue) - 1) + len(arrivals[k].get(step + 1, ()))
                         for k, queue in enumerate(waiting)]

        transfers = []
        for k, queue in enumerate(waiting):
            lights = ["R"] * 4
            grant = None
            if queue:
                heads = {}
                for vehicle in queue:
                    heads.setdefault(vehicle[:2], vehicle)

                def delay(vehicle):
                    _, dest = destination(k, len(roads), vehicle)
                    return 0 if dest is None else next_load[dest]

                vehicle = choose(list(heads.values()), rng, delay)
                direction, turn, grant = vehicle
                queue.remove(vehicle)
                lights[direction] = "GL" if turn == "L" else "G"
                out, dest = destination(k, len(roads), vehicle)
                if dest is not None:
                    transfers.append((dest, (out ^ 1, "S", grant)))
                    if algorithm == "greedy":
                        next_load[dest] += 1
                else:
                    remaining -= 1
            schedules[k]["phases"].append(lights)
            schedules[k]["grants"].append(grant)
        for dest, vehicle in transfers:
            waiting[dest].append(vehicle)
        if not remaining:
            return {"algorithm": algorithm, "seed": seed if algorithm == "random" else None, "nodes": schedules}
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
            result = generate(body["scenario"], body["algorithm"], body.get("seed"))
            self.reply(200, "application/json", json.dumps(result).encode())
        except (ValueError, TypeError, KeyError) as error:
            self.reply(400, "text/plain; charset=utf-8", str(error).encode())


def existing_simulator(port):
    try:
        with closing(HTTPConnection("127.0.0.1", port, timeout=1)) as connection:
            connection.request("GET", "/")
            response = connection.getresponse()
            return response.status == 200 and b'name="traffic-simulator" content="multi"' in response.read(1024)
    except (OSError, HTTPException):
        return False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("algorithm", choices=[*ALGORITHMS, "serve"])
    parser.add_argument("scenario", nargs="?", type=Path)
    parser.add_argument("seed", nargs="?", type=int)
    parser.add_argument("--port", type=int, default=8766, help="HTTP port in serve mode")
    args = parser.parse_args()
    if args.algorithm == "serve":
        try:
            with SimulatorServer(("127.0.0.1", args.port), Simulator) as server:
                print(f"http://127.0.0.1:{server.server_port}/", flush=True)
                server.serve_forever()
        except KeyboardInterrupt:
            pass
        except OSError as error:
            if existing_simulator(args.port):
                print(f"이미 실행 중인 시뮬레이터 http://127.0.0.1:{args.port}/", flush=True)
            else:
                parser.exit(1, f"Could not serve on port {args.port}: {error}\n"
                               "Stop the existing server or specify another port with --port.\n")
    else:
        if not args.scenario:
            parser.error("Provide a scenario JSON file")
        try:
            data = json.loads(args.scenario.read_text(encoding="utf-8-sig"))
            print(json.dumps(generate(data, args.algorithm, args.seed), indent=2))
        except (ValueError, KeyError, TypeError, OSError) as error:
            parser.exit(1, f"{error}\n")
