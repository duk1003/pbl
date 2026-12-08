"""Serve the grid simulator and its browser playback on localhost."""

import argparse
import json
import socket
import webbrowser
from contextlib import closing
from decimal import Decimal
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from math import ceil
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlsplit

if __package__:
    from .simulator import (MAX_PRESSURE_POLICY, POLICIES, SIDES,
                            FiniteEdge, InfiniteEdge, demo_vehicles, find_vehicle_path, load_scenario, point_id)
else:
    from simulator import (MAX_PRESSURE_POLICY, POLICIES, SIDES,
                           FiniteEdge, InfiniteEdge, demo_vehicles, find_vehicle_path, load_scenario, point_id)


ROOT = Path(__file__).resolve().parent
EXTRACTED = ROOT.parent / "map_road_importer" / "extracted"
DEFAULT_PORT = 8767
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/geographic.js": ("geographic.js", "text/javascript; charset=utf-8"),
    "/api/scenario": ("scenario.json", "application/json; charset=utf-8"),
    "/api/corridor": ("corridor.json", "application/json; charset=utf-8"),
}


def saved_road_networks():
    if not EXTRACTED.is_dir():
        return {}
    return {file.name: file for file in sorted(EXTRACTED.iterdir(), key=lambda file: file.name.casefold())
            if file.suffix.lower() == ".json" and not file.name.lower().endswith(".report.json")
            and not file.name.startswith(".") and not file.is_symlink() and file.is_file()}


def serve_road_network(handler, request):
    prefix = "/api/road-networks"
    try:
        files = saved_road_networks()
        if request.path == prefix:
            details = {}
            for name, file in files.items():
                try:
                    scenario = json.loads(file.read_bytes())
                except (OSError, ValueError):
                    continue
                if isinstance(scenario, dict):
                    presets = scenario.get("demand_presets")
                    details[name] = {"label": scenario.get("map_name", name),
                                     "congestion": isinstance(presets, dict) and isinstance(presets.get("congestion"), list)}
            handler.send_json(200, {"networks": list(files), "details": details})
            return
        name = unquote(request.path.removeprefix(prefix + "/"))
        preset = parse_qs(request.query).get("preset", [None])[0]
        if name not in files and name in ("gongneung_congestion.json", "postech_congestion.json"):
            name = name.removesuffix("_congestion.json") + "_map.json"
            preset = preset or "congestion"
        if name not in files:
            raise FileNotFoundError
        body = files[name].read_bytes()
        if preset is not None:
            if preset not in ("example", "congestion"):
                handler.send_json(400, {"error": "예제 종류를 확인하세요."})
                return
            scenario = json.loads(body)
            if not isinstance(scenario, dict):
                raise ValueError
            presets = scenario.pop("demand_presets", None)
            if preset == "congestion":
                if not isinstance(presets, dict) or not isinstance(presets.get(preset), list):
                    handler.send_json(404, {"error": "이 도로망에는 혼잡 예제가 없습니다."})
                    return
                scenario["vehicles"] = presets[preset]
            body = (json.dumps(scenario, ensure_ascii=False, indent=2) + "\n").encode()
        handler.reply(200, "application/json; charset=utf-8", body)
    except FileNotFoundError:
        handler.send_json(404, {"error": "선택한 도로망 파일이 없습니다. 목록을 새로고침하세요."})
    except (OSError, ValueError):
        handler.send_json(500, {"error": "저장된 도로망을 읽지 못했습니다."})


def simulate_for_web(scenario, max_steps, progress=None):
    if progress:
        progress(None, "교차로와 차로를 구성하고 있습니다.")
    sim = load_scenario(scenario)
    geographic = "geographic" in scenario
    nodes = {
        point_id(intersection.point): [pattern.allowed for pattern in
                                      (sim.control.patterns_for(len(intersection.inward_edges))
                                       if sim.control and intersection.signalized else intersection.patterns)]
        for intersection in sim.intersections
    }
    ports = {}
    explicit_ports = {}
    arms = {}
    approach_lanes = {}
    roads = []
    first_edge = next((edge for node in sim.intersections for edge in node.inward_edges if edge is not None), None)
    lane_kinds = [lane.movements for lane in first_edge.lanes] if first_edge else []
    geo_arms, geo_edges, geo_travel, geo_incoming, geo_lane_counts = {}, {}, {}, {}, {}
    geo_storage = {}
    entries, exits = [], []
    for intersection in sim.intersections:
        point = point_id(intersection.point)
        arms[point] = [None] * 4
        approach_lanes[point] = [[lane.movements for lane in edge.lanes] if edge else []
                                 for edge in intersection.inward_edges]
        if geographic:
            geo_arms[point] = []
            geo_incoming[point] = [edge.id if edge else None for edge in intersection.inward_edges]
            for slot, (incoming, outgoing) in enumerate(zip(intersection.inward_edges, intersection.outward_edges)):
                line = outgoing.shape if outgoing else incoming.shape[::-1]
                geo_arms[point].append(line)
                for edge, names in ((incoming, entries), (outgoing, exits)):
                    if edge is not None:
                        geo_edges[edge.id] = edge.shape
                        geo_travel[edge.id] = edge.travel_seconds
                        geo_lane_counts[edge.id] = max(1, len(edge.lanes))
                    if isinstance(edge, InfiniteEdge):
                        name = edge.id.rsplit(":", 1)[0]
                        names.append(name)
                        ports[name] = (point, slot)
                if isinstance(incoming, FiniteEdge):
                    name, direction = incoming.id.rsplit(":", 1)
                    geo_storage.setdefault(name, {})[direction] = incoming
            continue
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
    if geographic:
        rows = cols = 1
        roads = [road["id"] for road in scenario["geographic"]["roads"]]
    elif "roads" in scenario:
        rows = 1 + max(intersection.point[0] for intersection in sim.intersections)
        cols = 1 + max(intersection.point[1] for intersection in sim.intersections)
    else:
        rows, cols = scenario["rows"], scenario["cols"]
    storage_limits = {}
    for name, directions in geo_storage.items():
        limits = {direction: sum(ceil(lane.vehicle_capacity) for lane in edge.lanes)
                  for direction, edge in directions.items()}
        shared = next(iter(directions.values())).road_capacity
        total = sum(limits.values())
        storage_limits[name] = {"directions": limits, "total": min(total, shared.limit) if shared else total}
    frames = []

    def record(event):
        queues, transit = [], []
        tick = sim.tick - 1

        def travel(vehicle, edge, lane=0):
            departed = vehicle.queued_since - edge.travel_ticks
            transit.append((vehicle.id, edge.id, float(departed * sim.time_step), lane))

        for intersection in sim.intersections:
            point = point_id(intersection.point)
            for direction, edge in enumerate(intersection.inward_edges):
                if edge is None:
                    continue
                for lane_index, lane in enumerate(edge.lanes):
                    waiting = []
                    for vehicle in lane.vehicles:
                        if geographic and vehicle.queued_since > tick:
                            travel(vehicle, edge, lane_index)
                        else:
                            waiting.append(vehicle.id)
                    if waiting:
                        queues.append((point, direction, lane_index, waiting))
        if geographic:
            for vehicle in sim.exiting:
                travel(vehicle, vehicle.destination)
        storage = {}
        full_roads = []
        for name, directions in geo_storage.items():
            occupancy = {direction: sum(len(lane.vehicles) for lane in edge.lanes)
                         for direction, edge in directions.items()}
            storage[name] = occupancy
            limits = storage_limits[name]
            if (sum(occupancy.values()) >= limits["total"] > 0
                    or any(lane.vehicle_capacity > 0 and lane.is_full()
                           for edge in directions.values() for lane in edge.lanes)):
                full_roads.append(name)
        frames.append({**event, "queues": queues, **({"transit": transit, "road_occupancy": storage,
                                                      "full_roads": full_roads} if geographic else {})})
        if progress:
            progress(max(sim.tick / max_steps, len(sim.arrivals) / (sim.total or 1)),
                     f"계산 {sim.tick} · 도착 {len(sim.arrivals)} / {sim.total}대")

    summary = sim.run(max_steps, record)
    if progress:
        progress(1, "시뮬레이션 계산 완료")
    return {"rows": rows, "cols": cols, "patterns": nodes, "roads": roads, "explicit_ports": explicit_ports,
            "ports": ports, "arms": arms, "lane_kinds": lane_kinds, "approach_lanes": approach_lanes,
            **({"geometry": {"arms": geo_arms, "edges": geo_edges, "travel_seconds": geo_travel,
                             "incoming_edges": geo_incoming, "edge_lane_counts": geo_lane_counts},
                "time_step_seconds": float(sim.time_step), "entry_ports": entries, "exit_ports": exits,
                "road_capacities": storage_limits}
               if geographic else {}),
            "frames": frames, "summary": summary}


def compare_for_web(scenario, max_steps, progress=None):
    settings = scenario.get("control", {})
    results = {}
    evaluate = settings.get("policy") == MAX_PRESSURE_POLICY
    for index, policy in enumerate(POLICIES):
        if progress:
            progress(index / len(POLICIES), f"알고리즘 비교 {index + 1} / {len(POLICIES)} · {policy}")
        control = {**settings, "policy": policy}
        results[policy] = load_scenario({**scenario, "control": control}).run(max_steps, evaluate=evaluate)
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
            serve_road_network(self, request)
            return
        asset = ASSETS.get(path)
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
