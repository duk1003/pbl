"""Serve the grid simulator and its browser playback on localhost."""

import argparse
import json
import socket
import webbrowser
from contextlib import closing
from decimal import Decimal
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from time import monotonic
from urllib.parse import unquote, urlsplit

if __package__:
    from .geo_engine import web as current
    from .geo_engine.clearance import count_all_red, display_patterns
    from .geo_engine.simulator import ALL_POLICIES, ADVANCED_POLICIES, BUCHEON_INPUT_IDS, FULL_PHASE_DP_POLICIES
    from .simulator import InfiniteEdge, POLICIES, demo_vehicles, find_vehicle_path, load_scenario, point_id
else:
    from geo_engine import web as current
    from geo_engine.clearance import count_all_red, display_patterns
    from geo_engine.simulator import ALL_POLICIES, ADVANCED_POLICIES, BUCHEON_INPUT_IDS, FULL_PHASE_DP_POLICIES
    from simulator import InfiniteEdge, POLICIES, demo_vehicles, find_vehicle_path, load_scenario, point_id


ROOT = Path(__file__).resolve().parent
DEFAULT_PORT = 8770
TEST_INPUTS = ROOT / "test_inputs"
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/geographic.js": ("geographic.js", "text/javascript; charset=utf-8"),
    "/assets/grass.png": ("assets/grass.png", "image/png"),
    "/api/scenario": ("scenario.json", "application/json; charset=utf-8"),
    "/api/corridor": ("corridor.json", "application/json; charset=utf-8"),
    "/api/max-pressure-example": ("max_pressure_example.json", "application/json; charset=utf-8"),
}


def uses_current_engine(scenario):
    control = scenario.get("control", {})
    return (any(key in scenario for key in ("geographic", "roads", "edge_lanes"))
            or control.get("policy") in (*ADVANCED_POLICIES, *BUCHEON_INPUT_IDS, *FULL_PHASE_DP_POLICIES)
            or (control.get("policy") == current.MAX_PRESSURE_POLICY and "durations" not in control)
            or any(key in control for key in ("pattern", "first", "second")))


def simulation_progress(sim, max_steps):
    return max(sim.tick / max_steps, len(sim.arrivals) / sim.total if sim.total else 1)


def simulate_for_web(scenario, max_steps, progress=None):
    if uses_current_engine(scenario):
        return current.simulate_for_web(scenario, max_steps, progress)
    if progress:
        progress(None, "교차로와 차로를 구성하고 있습니다.")
    sim = load_scenario(scenario)
    nodes = {
        point_id(intersection.point): display_patterns(
            sim.control.patterns if sim.control else intersection.patterns, len(intersection.inward_edges))
        for intersection in sim.intersections
    }
    ports = {}
    arms = {}
    for intersection in sim.intersections:
        point = point_id(intersection.point)
        arms[point] = [None] * 4
        for direction, edge in enumerate(intersection.outward_edges):
            if isinstance(edge, InfiniteEdge):
                name = edge.id[:-4]
                ports[name] = (point, direction)
                arms[point][direction] = name
    lane_kinds = [lane.movements for lane in sim.intersections[0].inward_edges[0].lanes]
    frames = []

    def record(event):
        queues = []
        for intersection in sim.intersections:
            point = point_id(intersection.point)
            for direction, edge in enumerate(intersection.inward_edges):
                for movement, lane in enumerate(edge.lanes):
                    if lane.vehicles:
                        queues.append((point, direction, movement, [vehicle.id for vehicle in lane.vehicles]))
        frames.append({**event, "queues": queues})
        if progress:
            progress(simulation_progress(sim, max_steps),
                     f"계산 {sim.tick} step · 도착 {len(sim.arrivals)} / {sim.total}대 · 최대 {max_steps} steps")

    summary = sim.run(max_steps, record, evaluate=True)
    if progress:
        progress(1, "시뮬레이션 계산 완료" if summary["complete"] else
                 "도로가 막혔습니다" if summary["deadlocked"] else "실행 step 한도까지 계산 완료")
    return {"rows": scenario["rows"], "cols": scenario["cols"], "patterns": nodes,
            "ports": ports, "arms": arms, "lane_kinds": lane_kinds,
            "frames": frames, "summary": summary}


def scenario_for_policy(scenario, policy):
    if policy == "preset":
        return {key: value for key, value in scenario.items() if key != "control"}
    if policy not in ALL_POLICIES:
        raise ValueError("신호 정책을 확인하세요.")
    control = {**scenario.get("control", {}), "policy": policy}
    if policy == "bucheon_tod" and "start_time" not in control:
        control["start_time"] = scenario.get("test_case", {}).get("bucheon_start_time", "08:00")
    return {**scenario, "control": control}


def compare_for_web(scenario, max_steps, progress=None, policies=None):
    if policies is None:
        policies = POLICIES
    if (not isinstance(policies, (list, tuple)) or not policies
            or any(not isinstance(policy, str) or policy not in (*ALL_POLICIES, "preset") for policy in policies)):
        raise ValueError("비교할 신호 정책을 하나 이상 선택하세요.")
    policies = tuple(dict.fromkeys(policies))
    results = {}
    for index, policy in enumerate(policies):
        if progress:
            progress(index / len(policies), f"알고리즘 비교 {index + 1} / {len(policies)} · {policy}")
        entry = scenario_for_policy(scenario, policy)
        modern = uses_current_engine(entry)

        def record(event):
            if watch:
                watch.record(event)
            if progress:
                progress((index + simulation_progress(sim, max_steps)) / len(policies),
                         f"{policy} · 계산 {sim.tick} step · 도착 {len(sim.arrivals)} / {sim.total}대")

        try:
            sim = (current.load_scenario if modern else load_scenario)(entry)
            watch = current.SpillbackWatch(sim, entry["spillback_watch"]) if modern and "spillback_watch" in entry else None
            results[policy] = sim.run(max_steps, record if progress or watch else None, evaluate=True)
            if watch:
                results[policy]["spillback"] = watch.report()
        except ValueError as error:
            results[policy] = {"planning_error": str(error), "scheduled_all_red_steps": count_all_red(0, max_steps)}
        if progress:
            progress((index + 1) / len(policies), f"{policy} 비교 완료")
    return results


class Server(ThreadingHTTPServer):
    allow_reuse_address = not hasattr(socket, "SO_EXCLUSIVEADDRUSE")

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content_type, body):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, status, data):
        self.reply(status, "application/json; charset=utf-8", json.dumps(data, ensure_ascii=False).encode())

    def do_GET(self):
        request = urlsplit(self.path)
        path = request.path
        if path == "/api/road-networks" or path.startswith("/api/road-networks/"):
            current.serve_road_network(self, request)
            return
        for prefix, catalog in (("/api/test-inputs", "index.json"), ("/api/bucheon-samples", "bucheon_samples.json")):
            if path == prefix or path.startswith(prefix + "/"):
                self.serve_test_input(path, prefix, catalog)
                return
        asset = ASSETS.get(path)
        if asset is None:
            self.send_error(404)
            return
        filename, content_type = asset
        self.reply(200, content_type, (ROOT / filename).read_bytes())

    def serve_test_input(self, path, prefix, catalog):
        try:
            index = json.loads((TEST_INPUTS / catalog).read_bytes())
            if path == prefix:
                self.send_json(200, index)
                return
            case_id = unquote(path.removeprefix(prefix + "/"))
            filename = next((entry["file"] for entry in index if entry["id"] == case_id), None)
            if filename is None and prefix == "/api/test-inputs" and case_id.startswith("bucheon_2x3__sample_"):
                samples = json.loads((TEST_INPUTS / "bucheon_samples.json").read_bytes())
                filename = next((entry["file"] for entry in samples if entry["id"] == case_id), None)
            if filename is None or Path(filename).name != filename:
                self.send_json(404, {"error": "선택한 테스트 입력이 없습니다."})
                return
            self.reply(200, "application/json; charset=utf-8", (TEST_INPUTS / filename).read_bytes())
        except (OSError, ValueError):
            self.send_json(500, {"error": "테스트 입력을 읽지 못했습니다."})

    def do_POST(self):
        if self.path not in ("/api/simulate", "/api/compare", "/api/demo", "/api/route"):
            self.send_error(404)
            return
        streaming = False
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 64_000_000:
                raise ValueError("시나리오 크기는 64 MB 이하여야 합니다.")
            payload = json.loads(self.rfile.read(size), parse_float=Decimal)
            steps = payload.get("max_steps", 10000)
            if type(steps) is not int or not 1 <= steps <= 10000:
                raise ValueError("재생 step 한도는 1~10000 사이의 정수로 입력하세요.")
            scenario = payload["scenario"]
            progress = None
            if "application/x-ndjson" in self.headers.get("Accept", ""):
                self.send_response(200)
                self.send_header("Content-Type", "application/x-ndjson; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                streaming = True
                last_sent = [0, -1]

                def emit(event):
                    self.wfile.write((json.dumps(event, ensure_ascii=False) + "\n").encode())
                    self.wfile.flush()

                def progress(value, message):
                    now = monotonic()
                    if (value is None or value in (0, 1) or now - last_sent[0] >= .06
                            or abs(value - last_sent[1]) >= .02):
                        emit({"type": "progress", "value": value, "message": message})
                        last_sent[:] = [now, value if value is not None else -1]

                progress(None, "요청을 처리하고 있습니다.")
            if self.path == "/api/demo":
                demand = {key: value for key, value in scenario.items() if key != "control"}
                if any(key in demand for key in ("geographic", "roads", "edge_lanes")):
                    vehicles = current.demo_vehicles(demand)
                else:
                    vehicles = demo_vehicles(demand, progress)
                result = {"vehicles": vehicles}
            elif self.path == "/api/route":
                if progress:
                    progress(None, "통과 가능한 차량 경로를 탐색하고 있습니다.")
                options = payload["options"]
                route = current.find_vehicle_path if uses_current_engine(scenario) else find_vehicle_path
                result = {"path": route(scenario, options["start"], options["destination"])}
            elif self.path == "/api/compare":
                result = compare_for_web(scenario, steps, progress, payload.get("options", {}).get("policies"))
            else:
                policy = payload.get("options", {}).get("policy")
                if policy is not None:
                    scenario = scenario_for_policy(scenario, policy)
                result = simulate_for_web(scenario, steps, progress)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            if streaming:
                try:
                    emit({"type": "error", "error": str(error)})
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_json(400, {"error": str(error)})
            return
        except (BrokenPipeError, ConnectionResetError):
            return
        try:
            if streaming:
                progress(None, "계산 결과를 전송하고 있습니다.")
                emit({"type": "result", "data": result})
            else:
                self.send_json(200, result)
        except (BrokenPipeError, ConnectionResetError):
            pass


def existing_simulator(port):
    try:
        with closing(HTTPConnection("127.0.0.1", port, timeout=1)) as connection:
            connection.request("GET", "/")
            response = connection.getresponse()
            return response.status == 200 and b'name="traffic-simulator" content="simulator-final"' in response.read(1024)
    except (OSError, HTTPException):
        return False


def show_url(port, open_browser):
    url = f"http://127.0.0.1:{port}/"
    print(url, flush=True)
    if open_browser and not webbrowser.open(url):
        print("브라우저 주소창에 위 주소를 붙여넣으세요.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--open", action="store_true", help="open the running simulator in a browser")
    args = parser.parse_args()
    try:
        try:
            server = Server(("127.0.0.1", args.port), Handler)
        except OSError:
            if existing_simulator(args.port):
                print("격자 시뮬레이터가 이미 실행 중입니다.", flush=True)
                show_url(args.port, args.open)
                return
            if not args.open or args.port != DEFAULT_PORT:
                raise
            server = Server(("127.0.0.1", 0), Handler)
        with server:
            show_url(server.server_port, args.open)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
