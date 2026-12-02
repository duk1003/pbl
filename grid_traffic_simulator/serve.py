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

from simulator import FiniteEdge, InfiniteEdge, POLICIES, SIDES, demo_vehicles, find_vehicle_path, load_scenario, point_id


ROOT = Path(__file__).resolve().parent
DEFAULT_PORT = 8767
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/api/scenario": ("scenario.json", "application/json; charset=utf-8"),
    "/api/corridor": ("corridor.json", "application/json; charset=utf-8"),
}


def simulate_for_web(scenario, max_steps):
    sim = load_scenario(scenario)
    nodes = {
        point_id(intersection.point): [pattern.allowed for pattern in
                                      (sim.control.patterns if sim.control else intersection.patterns)]
        for intersection in sim.intersections
    }
    ports = {}
    explicit_ports = {}
    arms = {}
    roads = []
    lane_kinds = [lane.movements for lane in sim.intersections[0].inward_edges[0].lanes]
    for intersection in sim.intersections:
        point = point_id(intersection.point)
        arms[point] = [None] * 4
        for direction, edge in enumerate(intersection.outward_edges):
            if isinstance(edge, InfiniteEdge):
                name = edge.id[:-4]
                ports[name] = (point, direction)
                if "roads" not in scenario or name in scenario.get("ports", {}):
                    explicit_ports[name] = (*intersection.point, SIDES[direction])
                arms[point][direction] = name
            elif isinstance(edge, FiniteEdge):
                arms[point][direction] = sum(abs(a - b) for a, b in zip(edge.tail, edge.head))
                if edge.tail < edge.head:
                    road = (edge.tail, edge.head)
                    if edge.road_capacity is not None:
                        road += (edge.road_capacity.limit,)
                    roads.append(road)
    if "roads" in scenario:
        rows = 1 + max(intersection.point[0] for intersection in sim.intersections)
        cols = 1 + max(intersection.point[1] for intersection in sim.intersections)
    else:
        rows, cols = scenario["rows"], scenario["cols"]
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

    summary = sim.run(max_steps, record)
    return {"rows": rows, "cols": cols, "patterns": nodes, "roads": roads, "explicit_ports": explicit_ports,
            "ports": ports, "arms": arms, "lane_kinds": lane_kinds,
            "frames": frames, "summary": summary}


def compare_for_web(scenario, max_steps):
    settings = scenario.get("control", {})
    results = {}
    for policy in POLICIES:
        control = {**settings, "policy": policy}
        results[policy] = load_scenario({**scenario, "control": control}).run(max_steps)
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
        asset = ASSETS.get(self.path)
        if asset is None:
            self.send_error(404)
            return
        filename, content_type = asset
        self.reply(200, content_type, (ROOT / filename).read_bytes())

    def do_POST(self):
        if self.path not in ("/api/simulate", "/api/compare", "/api/demo", "/api/route"):
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 2_000_000:
                raise ValueError("시나리오 크기는 2 MB 이하여야 합니다.")
            payload = json.loads(self.rfile.read(size), parse_float=Decimal)
            steps = payload.get("max_steps", 10000)
            if type(steps) is not int or not 1 <= steps <= 10000:
                raise ValueError("재생 단계 한도는 1~10000 사이의 정수로 입력하세요.")
            scenario = payload["scenario"]
            if self.path == "/api/demo":
                result = {"vehicles": demo_vehicles(scenario)}
            elif self.path == "/api/route":
                options = payload["options"]
                result = {"path": find_vehicle_path(scenario, options["start"], options["destination"])}
            elif self.path == "/api/compare":
                result = compare_for_web(scenario, steps)
            else:
                result = simulate_for_web(scenario, steps)
        except (ValueError, KeyError, TypeError, AttributeError) as error:
            self.send_json(400, {"error": str(error)})
            return
        self.send_json(200, result)


def existing_simulator(port):
    try:
        with closing(HTTPConnection("127.0.0.1", port, timeout=1)) as connection:
            connection.request("GET", "/")
            response = connection.getresponse()
            return response.status == 200 and b'name="traffic-simulator" content="grid"' in response.read(1024)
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
