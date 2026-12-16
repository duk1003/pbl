"""Web simulation and saved road networks for geographic scenarios."""

import json
from math import ceil
from pathlib import Path
from urllib.parse import parse_qs, unquote

from .clearance import display_patterns

from .network_dp import PlanningError
from .simulator import (MAX_PRESSURE_POLICY, POLICIES, SIDES, FiniteEdge, InfiniteEdge,
                        demo_vehicles, find_vehicle_path, load_scenario, point_id)


EXTRACTED = Path(__file__).resolve().parent.parent / "map_road_importer" / "extracted"


class SpillbackWatch:
    """Measure blocked entry and its queue on the same upstream lane."""

    def __init__(self, sim, settings):
        edges = {edge.id: edge for node in sim.intersections for edge in node.inward_edges
                 if isinstance(edge, FiniteEdge)}
        self.upstream = edges.get(settings["upstream"])
        self.downstream = edges.get(settings["downstream"])
        if not self.upstream or not self.downstream or self.upstream.head != self.downstream.tail:
            raise ValueError("차로 차단 관측에는 서로 연결된 두 도로가 필요합니다.")
        self.turning = {v.id for _, v in sim.pending if v.destination.id == settings["destination_edge"]}
        self.sim = sim
        self.blocked_steps = 0
        self.peak_followers = 0
        self.peak_step = None
        self.single_lane_step = None
        self.single_lane_followers = 0
        self.other_lane_passes = 0

    def record(self, event):
        tick = self.sim.tick - 1
        candidates = {vehicle for vehicle, target in event["blocked"]
                      if target == self.downstream.id and vehicle in self.turning}
        blocked, followers = [], 0
        for lane in self.upstream.lanes:
            if lane.vehicles and lane.vehicles[0].id in candidates:
                blocked.append(lane.vehicles[0].id)
                followers += sum(vehicle.id not in self.turning and vehicle.queued_since <= tick
                                 for vehicle in lane.vehicles)
        if not blocked:
            return None
        other_passes = sum(vehicle not in self.turning and target == self.downstream.id
                           for vehicle, target in event["moved"])
        self.blocked_steps += 1
        self.other_lane_passes += other_passes
        if self.peak_step is None or followers > self.peak_followers:
            self.peak_step = self.sim.tick
            self.peak_followers = followers
        if len(blocked) == 1 and other_passes and followers > self.single_lane_followers:
            self.single_lane_step = self.sim.tick
            self.single_lane_followers = followers
        return {"blocked": blocked, "followers": followers, "other_lane_passes": other_passes}

    def report(self):
        return {"blocked_seconds": float(self.blocked_steps * self.sim.time_step),
                "peak_followers": self.peak_followers, "peak_step": self.peak_step,
                "single_lane_step": self.single_lane_step,
                "other_lane_passes": self.other_lane_passes}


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
    watch = SpillbackWatch(sim, scenario["spillback_watch"]) if "spillback_watch" in scenario else None
    geographic = "geographic" in scenario
    nodes = {
        point_id(intersection.point): display_patterns(
            sim.control.patterns_at(intersection) if sim.control and intersection.signalized else intersection.patterns,
            len(intersection.inward_edges), intersection.signalized)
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
        frame = {**event, "queues": queues, **({"transit": transit, "road_occupancy": storage,
                                               "full_roads": full_roads} if geographic else {})}
        if watch:
            frame["spillback"] = watch.record(event)
        frames.append(frame)
        if progress:
            progress(max(sim.tick / max_steps, len(sim.arrivals) / (sim.total or 1)),
                     f"계산 {sim.tick} · 도착 {len(sim.arrivals)} / {sim.total}대")

    summary = sim.run(max_steps, record)
    if watch:
        summary["spillback"] = watch.report()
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
    for index, policy in enumerate(POLICIES):
        if progress:
            progress(index / len(POLICIES), f"알고리즘 비교 {index + 1} / {len(POLICIES)} · {policy}")
        control = {**settings, "policy": policy}
        sim = load_scenario({**scenario, "control": control})
        try:
            results[policy] = sim.run(max_steps, evaluate=True)
        except PlanningError as error:
            results[policy] = {"planning_error": str(error)}
    return results
