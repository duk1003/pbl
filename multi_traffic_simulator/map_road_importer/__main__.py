"""Convert a rectangular OpenStreetMap extract to a Grid simulator scenario."""

import argparse
import heapq
import json
import math
import re
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from urllib.error import URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen
from xml.etree import ElementTree

if __package__ == "multi_traffic_simulator.map_road_importer":
    from ..geo_engine.simulator import load_scenario, point_id, road_connections
else:
    from geo_engine.simulator import load_scenario, point_id, road_connections


OVERPASS = "https://overpass-api.de/api/interpreter"
EXTRACTED = Path(__file__).resolve().parent / "extracted"
ROAD_TYPES = ("trunk", "primary", "secondary", "tertiary", "unclassified", "residential", "living_street")
ESTIMATED_SPEEDS = {"trunk": 50, "primary": 40, "secondary": 35, "tertiary": 30,
                    "unclassified": 25, "residential": 25, "living_street": 15}
OPPOSITE = {"E": "W", "W": "E", "N": "S", "S": "N"}
ATTRIBUTION = "© OpenStreetMap contributors (ODbL), https://www.openstreetmap.org/copyright"
TURN_MOVEMENTS = {"left": "L", "slight_left": "L", "sharp_left": "L", "through": "S",
                  "right": "R", "slight_right": "R", "sharp_right": "R"}


@dataclass(frozen=True)
class Bounds:
    south: float
    west: float
    north: float
    east: float

    def on_border(self, point):
        lat, lon = point
        return min(abs(lat - self.south), abs(lat - self.north),
                   abs(lon - self.west), abs(lon - self.east)) < 1e-10

    def clip(self, a, b):
        """Find the interval of the segment between a and b inside the box."""
        start, end = 0.0, 1.0
        for x, y, low, high in zip(a, b, (self.south, self.west), (self.north, self.east)):
            delta = y - x
            if delta == 0:
                if not low <= x <= high:
                    return None
                continue
            entry, exit = sorted(((low - x) / delta, (high - x) / delta))
            start, end = max(start, entry), min(end, exit)
        return (start, end) if start < end else None


def download_osm(bounds, endpoint):
    box = f"{bounds.south},{bounds.west},{bounds.north},{bounds.east}"
    highway = "|".join(ROAD_TYPES)
    query = f'[out:json][timeout:25];way["highway"~"^({highway})$"]({box});(._;>;);out body;'
    request = Request(endpoint, data=urlencode({"data": query}).encode(),
                      headers={"User-Agent": "PBL-Grid-Road-Importer/1.0", "Accept": "application/json"})
    with urlopen(request, timeout=40) as response:
        return json.load(response)


def read_osm(path, bounds, endpoint):
    if path is None:
        data = download_osm(bounds, endpoint)
    elif path.suffix.lower() == ".json":
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    else:
        root = ElementTree.parse(path).getroot()
        if root.tag != "osm":
            raise ValueError("OpenStreetMap .osm XML 또는 Overpass JSON 파일을 지정하세요.")
        nodes, ways = {}, {}
        for element in root:
            tags = {tag.attrib["k"]: tag.attrib["v"] for tag in element.findall("tag")}
            if element.tag == "node":
                nodes[element.attrib["id"]] = ((float(element.attrib["lat"]), float(element.attrib["lon"])), tags)
            elif element.tag == "way":
                ways[element.attrib["id"]] = ([child.attrib["ref"] for child in element.findall("nd")], tags)
        return nodes, ways

    if data.get("remark"):
        raise ValueError(f"Overpass 응답이 불완전합니다. {data['remark']}")
    nodes, ways = {}, {}
    for element in data["elements"]:
        key, tags = str(element["id"]), element.get("tags", {})
        if element["type"] == "node":
            nodes[key] = ((element["lat"], element["lon"]), tags)
        elif element["type"] == "way":
            refs = list(map(str, element["nodes"]))
            ways[key] = (refs, tags)
            for ref, point in zip(refs, element.get("geometry", ())):
                if point is not None:
                    nodes.setdefault(ref, ((point["lat"], point["lon"]), {}))
    return nodes, ways


def way_direction(tags):
    default = "yes" if tags.get("junction") in ("roundabout", "circular") else "no"
    return {"yes": 1, "1": 1, "true": 1, "-1": -1, "no": 0, "0": 0, "false": 0}.get(tags.get("oneway", default))


def skipped_way(tags, *, geographic=False):
    if tags.get("highway") not in ROAD_TYPES or tags.get("area") == "yes":
        return "unsupported_road_type"
    direction = way_direction(tags)
    if direction not in ((-1, 0, 1) if geographic else (0,)) or "oneway:conditional" in tags:
        return "oneway_or_directional"
    access = tags.get("motorcar", tags.get("motor_vehicle", tags.get("vehicle", tags.get("access"))))
    if access in ("no", "private", "agricultural", "forestry"):
        return "restricted_access"
    return None


def point_along(a, b, fraction):
    return tuple(x + (y - x) * fraction for x, y in zip(a, b))


def extract_segments(nodes, ways, bounds, *, geographic=False):
    coordinates, adjacency, segments = {}, defaultdict(set), defaultdict(dict)
    boundaries, excluded = set(), []
    for way_id, (refs, tags) in sorted(ways.items()):
        reason = skipped_way(tags, geographic=geographic)
        if reason:
            excluded.append({"way_id": way_id, "reason": reason})
            continue
        if any(ref not in nodes for ref in refs):
            excluded.append({"way_id": way_id, "reason": "missing_nodes"})
            continue
        for first, second in zip(refs, refs[1:]):
            a, b = sorted((first, second))
            start, end = nodes[a][0], nodes[b][0]
            if a == b or start == end:
                continue
            interval = bounds.clip(start, end)
            if interval is None:
                continue
            u, v = a, b
            if interval[0] != 0:
                u = f"boundary:{a}:{b}:0"
            if interval[1] != 1:
                v = f"boundary:{a}:{b}:1"
            coordinates[u], coordinates[v] = (point_along(start, end, fraction) for fraction in interval)
            for node in (u, v):
                if node.startswith("boundary:") or bounds.on_border(coordinates[node]):
                    boundaries.add(node)
            adjacency[u].add(v)
            adjacency[v].add(u)
            arc = tuple(sorted((u, v)))
            osm_direction = (u, v) if first == a else (v, u)
            segments[arc].setdefault(way_id, osm_direction)
    return coordinates, adjacency, segments, boundaries, excluded


def collapse_paths(adjacency, segments, anchors):
    visited, paths = set(), []
    for start in sorted(anchors):
        for neighbor in sorted(adjacency[start]):
            path, ways = [start], set()
            previous, current = start, neighbor
            while True:
                arc = tuple(sorted((previous, current)))
                if arc in visited:
                    break
                visited.add(arc)
                ways.update(segments[arc])
                path.append(current)
                if current in anchors:
                    paths.append((path, sorted(ways)))
                    break
                next_node, = adjacency[current] - {previous}
                previous, current = current, next_node
    unused = sorted({way for arc in segments.keys() - visited for way in segments[arc]})
    return paths, unused


def heading(a, b):
    north = b[0] - a[0]
    east = (b[1] - a[1]) * math.cos(math.radians((a[0] + b[0]) / 2))
    if abs(east) >= abs(north):
        return "E" if east >= 0 else "W"
    return "N" if north >= 0 else "S"


def axis_positions(junctions, links, coordinates, axis):
    groups = {node: node for node in junctions}

    def root(node):
        while groups[node] != node:
            groups[node] = groups[groups[node]]
            node = groups[node]
        return node

    equal_sides, positive = ("EW", "S") if axis == 0 else ("NS", "E")
    for a, b, side in links:
        if side in equal_sides:
            groups[root(b)] = root(a)
    members = defaultdict(list)
    for node in junctions:
        members[root(node)].append(node)
    order = {group: sum(coordinates[node][axis] for node in children) / len(children)
             * (-1 if axis == 0 else 1) for group, children in members.items()}
    following, incoming = defaultdict(set), dict.fromkeys(members, 0)
    for a, b, side in links:
        if side in equal_sides:
            continue
        start, end = (root(a), root(b)) if side == positive else (root(b), root(a))
        if end not in following[start]:
            following[start].add(end)
            incoming[end] += 1

    ready = [(order[group], group) for group in members if not incoming[group]]
    heapq.heapify(ready)
    positions = {}
    while ready:
        _, group = heapq.heappop(ready)
        positions[group] = len(positions)
        for target in following[group]:
            incoming[target] -= 1
            if not incoming[target]:
                heapq.heappush(ready, (order[target], target))
    if len(positions) != len(members):
        raise ValueError("방향을 유지한 격자 배치를 만들 수 없습니다.")
    return {node: positions[root(node)] for node in junctions}


def layout(links, ports, coordinates):
    junctions = sorted({node for a, b, _ in links for node in (a, b)} | {node for node, _ in ports})
    rows = axis_positions(junctions, links, coordinates, 0)
    cols = axis_positions(junctions, links, coordinates, 1)
    points = {node: [rows[node], cols[node]] for node in junctions}
    if len({tuple(point) for point in points.values()}) != len(points):
        raise ValueError("서로 다른 교차로가 같은 격자 좌표에 놓입니다.")
    roads = [[points[a], points[b]] for a, b, _ in links]
    explicit_ports = {f"OSM_{node}_{side}": [*points[node], side] for node, side in sorted(ports)}
    road_connections(roads, explicit_ports, auto_ports=False)
    return points, roads, explicit_ports


def path_length(path, coordinates):
    length = 0
    for first, second in zip(path, path[1:]):
        a, b = (coordinates[node] for node in (first, second))
        north = math.radians(b[0] - a[0])
        east = math.radians(b[1] - a[1]) * math.cos(math.radians((a[0] + b[0]) / 2))
        length += 6_371_000 * math.hypot(north, east)
    return round(length, 1)


def lane_count(value):
    return int(value) if value and value.isascii() and value.isdecimal() else None


def osm_lane_profile(tags, direction):
    opposite = "backward" if direction == "forward" else "forward"
    count = lane_count(tags.get(f"lanes:{direction}"))
    total = lane_count(tags.get("lanes"))
    other = lane_count(tags.get(f"lanes:{opposite}"))
    center = lane_count(tags.get("lanes:both_ways")) or 0
    count_source = "directional_count" if count is not None else None
    marks = tags.get(f"turn:lanes:{direction}")
    if way_direction(tags) == (1 if direction == "forward" else -1):
        if count is None and total is not None:
            count, count_source = total, "oneway_total"
        if marks is None:
            marks = tags.get("turn:lanes")
    entries = marks.split("|") if marks is not None else None
    if count is None and total is not None and other is not None and total > other + center:
        count, count_source = total - other - center, "inferred_from_total_and_opposite"
    if count is None and entries is not None:
        count, count_source = len(entries), "turn_lane_count"

    issues = []
    if count is None or count == 0:
        issues.append("missing_or_zero_directional_count")
        return None, count_source, issues
    if entries is not None and len(entries) != count:
        issues.append("turn_lane_count_mismatch")
        entries = None
    if entries is None:
        issues.append("missing_directional_turn_markings")
        return ["LSR"] * count, count_source, issues

    lanes = []
    for index, entry in enumerate(entries, 1):
        tokens = {token.strip() for token in entry.split(";")}
        mapped = {TURN_MOVEMENTS[token] for token in tokens & TURN_MOVEMENTS.keys()}
        if tokens & {"", "none"}:
            issues.append(f"unmarked_lane_{index}")
        unsupported = tokens - TURN_MOVEMENTS.keys() - {"", "none"}
        if unsupported:
            issues.append(f"unsupported_lane_{index}: {';'.join(sorted(unsupported))}")
        movements = "".join(turn for turn in "LSR" if turn in mapped)
        if not movements and tokens != {"reverse"}:
            movements = "LSR"
        lanes.append(movements)
    return lanes, count_source, issues


def approach_profile(upstream, downstream, segments, ways):
    sources = []
    for way_id, osm_direction in segments[tuple(sorted((upstream, downstream)))].items():
        direction = "forward" if osm_direction == (upstream, downstream) else "backward"
        tags = ways[way_id][1]
        if way_direction(tags) == (-1 if direction == "forward" else 1):
            continue
        lanes, count_source, issues = osm_lane_profile(tags, direction)
        sources.append({"way_id": way_id, "direction": direction, "lanes": lanes,
                        "count_source": count_source, "issues": issues,
                        "tags": {key: value for key, value in tags.items()
                                 if key == "lanes" or key.startswith(("lanes:", "turn:lanes"))}})
    layouts = {tuple(source["lanes"]) for source in sources if source["lanes"] is not None}
    if len(layouts) == 1:
        return {"status": "applied", "lanes": list(layouts.pop()), "sources": sources}
    return {"status": "conflicting_layouts" if layouts else "default_lanes", "sources": sources}


def speed_metadata(path, segments, ways):
    limits = {"forward": [], "backward": []}
    estimates = []
    for a, b in zip(path, path[1:]):
        sources = segments[tuple(sorted((a, b)))]
        estimates.append(min(ESTIMATED_SPEEDS[ways[way][1]["highway"]] for way in sources))
        for name, pair in (("forward", (a, b)), ("backward", (b, a))):
            values = []
            for way, orientation in sources.items():
                tags = ways[way][1]
                osm_direction = "forward" if orientation == pair else "backward"
                if way_direction(tags) == (-1 if osm_direction == "forward" else 1):
                    continue
                raw = tags.get(f"maxspeed:{osm_direction}", tags.get("maxspeed", ""))
                match = re.fullmatch(r"(\d+(?:\.\d+)?)\s*(mph|km/h|kmh)?", raw.strip().lower())
                if match and float(match[1]) > 0:
                    values.append(round(float(match[1]) * (1.609344 if match[2] == "mph" else 1), 3))
            limits[name].append(min(values, default=None))
    return {"speed_limit_kph": limits, "estimated_speed_kph": estimates}


def convert_geographic(nodes, ways, bounds):
    coordinates, adjacency, segments, boundaries, excluded = extract_segments(nodes, ways, bounds, geographic=True)
    signals = {node for node, (_, tags) in nodes.items() if tags.get("highway") == "traffic_signals"}

    def can_travel(a, b):
        return any(way_direction(ways[way][1]) in (0, 1 if orientation == (a, b) else -1)
                   for way, orientation in segments[tuple(sorted((a, b)))].items())

    anchors = set(boundaries) | (signals & coordinates.keys())
    for node, neighbors in adjacency.items():
        if len(neighbors) != 2:
            anchors.add(node)
        else:
            a, b = neighbors
            if can_travel(a, node) != can_travel(node, b) or can_travel(b, node) != can_travel(node, a):
                anchors.add(node)
    remaining = set(adjacency)
    for node in sorted(adjacency):
        if node not in remaining:
            continue
        component, work = {node}, [node]
        while work:
            for neighbor in adjacency[work.pop()] - component:
                component.add(neighbor)
                work.append(neighbor)
        remaining.difference_update(component)
        if anchors.isdisjoint(component):
            anchors.update(sorted(component)[:2])

    paths, _ = collapse_paths(adjacency, segments, anchors)
    geographic = {"nodes": {}, "roads": [], "ports": {}}
    approaches = {}
    imported = []
    for index, (path, way_ids) in enumerate(paths):
        pieces = [path]
        if path[0] == path[-1] or (path[0] in boundaries and path[-1] in boundaries):
            if len(path) == 2:
                u, v = path
                midpoint = f"split:{index}"
                coordinates[midpoint] = point_along(coordinates[u], coordinates[v], 0.5)
                for a, b in ((u, midpoint), (midpoint, v)):
                    segments[tuple(sorted((a, b)))] = {
                        way: (a, b) if orientation == (u, v) else (b, a)
                        for way, orientation in segments[tuple(sorted((u, v)))].items()}
                path = [u, midpoint, v]
            middle = len(path) // 2
            pieces = [path[:middle + 1], path[middle:]]
        for piece, path in enumerate(pieces):
            if path[0] in boundaries:
                path = path[::-1]
            a, b = path[0], path[-1]
            forward = all(can_travel(u, v) for u, v in zip(path, path[1:]))
            backward = all(can_travel(v, u) for u, v in zip(path, path[1:]))
            if not (forward or backward):
                excluded.append({"way_ids": way_ids, "reason": "conflicting_oneway_directions"})
                continue
            name = f"osm-{index + 1}-{piece + 1}"
            shape = [coordinates[node] for node in path]
            speeds = speed_metadata(path, segments, ways)
            geographic["nodes"][a] = coordinates[a]
            imported.append({"id": name, "endpoints": [a, b], "way_ids": way_ids,
                             "length_m": path_length(path, coordinates), **speeds})
            if b in boundaries:
                geographic["ports"][name] = {"node": a, "shape": shape, "enter": backward, "exit": forward, **speeds}
                if backward:
                    approaches[name + ":in"] = approach_profile(path[1], a, segments, ways)
            else:
                geographic["nodes"][b] = coordinates[b]
                geographic["roads"].append({"id": name, "from": a, "to": b, "shape": shape,
                                            "oneway": int(forward) - int(backward), **speeds})
                if forward:
                    approaches[name + ":forward"] = approach_profile(path[-2], b, segments, ways)
                if backward:
                    approaches[name + ":backward"] = approach_profile(path[1], a, segments, ways)

    edge_lanes = {edge: profile["lanes"] for edge, profile in approaches.items() if profile["status"] == "applied"}
    geographic["signalized_nodes"] = sorted(signals & geographic["nodes"].keys())
    scenario = {"geographic": geographic, "control": {"policy": "max_pressure", "pattern": "none"},
                "vehicles": [], "map_source": ATTRIBUTION}
    if edge_lanes:
        scenario["edge_lanes"] = edge_lanes
    load_scenario(scenario)
    report = {"source": ATTRIBUTION, "bounds": [bounds.south, bounds.west, bounds.north, bounds.east],
              "junctions": [{"osm_id": node, "latitude": lat, "longitude": lon,
                             "osm_traffic_signal": node in signals,
                             **({"signal_source_url": f"https://www.openstreetmap.org/node/{node}"}
                                if node in signals else {}),
                             **({"signal_name": nodes[node][1]["name"]}
                                if node in signals and "name" in nodes[node][1] else {})}
                            for node, (lat, lon) in geographic["nodes"].items()],
              "imported_paths": imported, "excluded_ways": excluded, "lane_approaches": approaches}
    return scenario, report


def convert(nodes, ways, bounds):
    coordinates, adjacency, segments, boundaries, excluded = extract_segments(nodes, ways, bounds)
    signals = {node for node, (_, tags) in nodes.items() if tags.get("highway") == "traffic_signals"}
    anchors = {node for node, neighbors in adjacency.items()
               if len(neighbors) != 2 or node in signals or node in boundaries}
    paths, unused = collapse_paths(adjacency, segments, anchors)
    links, ports, occupied = [], set(), set()
    imported, rejected, accepted_paths = [], [], []
    if unused:
        rejected.append({"way_ids": unused, "reason": "no_junction_in_loop"})
    priority = {kind: rank for rank, kind in enumerate(ROAD_TYPES)}
    paths.sort(key=lambda item: (min(priority[ways[way][1]["highway"]] for way in item[1]), item[0]))
    for path, way_ids in paths:
        if path[0] in boundaries and path[-1] not in boundaries:
            path.reverse()
        a, b = path[0], path[-1]
        details = {"endpoints": [a, b], "way_ids": way_ids, "length_m": path_length(path, coordinates)}
        if a == b or a in boundaries:
            rejected.append({**details, "reason": "loop_or_no_interior_junction"})
            continue
        if b in boundaries:
            side = heading(coordinates[a], coordinates[path[1]])
            directions, trial_links, trial_ports = {(a, side)}, links, ports | {(a, side)}
            details["port"] = f"OSM_{a}_{side}"
            details["boundary"] = coordinates[b]
        else:
            side = heading(coordinates[a], coordinates[b])
            directions, trial_links, trial_ports = {(a, side), (b, OPPOSITE[side])}, [*links, (a, b, side)], ports
            details["approach_adjusted"] = (side != heading(coordinates[a], coordinates[path[1]])
                                            or OPPOSITE[side] != heading(coordinates[b], coordinates[path[-2]]))
        if not directions.isdisjoint(occupied):
            rejected.append({**details, "reason": "approach_already_used"})
            continue
        try:
            layout(trial_links, trial_ports, coordinates)
        except ValueError as error:
            rejected.append({**details, "reason": "incompatible_grid_layout", "detail": str(error)})
            continue
        links, ports = trial_links, trial_ports
        occupied.update(directions)
        imported.append(details)
        accepted_paths.append(path)

    if not links and not ports:
        raise ValueError("이 범위에서 격자 모델에 연결 가능한 교차로를 찾지 못했습니다. 범위를 넓히거나 다른 위치를 선택하세요.")
    points, roads, explicit_ports = layout(links, ports, coordinates)
    edge_lanes, approaches = {}, {}
    for path, details in zip(accepted_paths, imported):
        a, b = path[0], path[-1]
        if "port" in details:
            edge = details["port"]
            approaches[edge + ":in"] = approach_profile(path[1], a, segments, ways)
            outgoing = approach_profile(path[-2], b, segments, ways)
            outgoing["status"] = "outside_simulation"
            approaches[edge + ":out"] = outgoing
        else:
            first, last = point_id(points[a]), point_id(points[b])
            approaches[f"{last}->{first}"] = approach_profile(path[1], a, segments, ways)
            approaches[f"{first}->{last}"] = approach_profile(path[-2], b, segments, ways)
    for edge, profile in approaches.items():
        if profile["status"] == "applied":
            edge_lanes[edge] = profile["lanes"]
    scenario = {"roads": roads, "ports": explicit_ports, "auto_ports": False,
                "control": {"policy": "fifo", "pattern": "none"}, "vehicles": [], "map_source": ATTRIBUTION}
    if edge_lanes:
        scenario["edge_lanes"] = edge_lanes
    load_scenario(scenario)
    report = {"source": ATTRIBUTION, "bounds": [bounds.south, bounds.west, bounds.north, bounds.east],
              "junctions": [{"osm_id": node, "latitude": coordinates[node][0], "longitude": coordinates[node][1],
                             "grid": points[node], "osm_traffic_signal": node in signals} for node in sorted(points)],
              "imported_paths": imported, "excluded_paths": rejected, "excluded_ways": excluded,
              "lane_approaches": approaches}
    return scenario, report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bbox", type=float, nargs=4, metavar=("SOUTH", "WEST", "NORTH", "EAST"), required=True)
    parser.add_argument("--osm", type=Path, help="Read a local .osm or Overpass .json file instead of downloading.")
    parser.add_argument("--endpoint", default=OVERPASS, help="Overpass API endpoint URL.")
    parser.add_argument("--grid", action="store_true", help="Export the legacy orthogonal grid instead of real geometry.")
    parser.add_argument("--output", "-o", type=Path, required=True,
                        help="Scenario JSON name in extracted/, or an explicit output path.")
    args = parser.parse_args()
    bounds = Bounds(*args.bbox)
    if not (-90 <= bounds.south < bounds.north <= 90 and -180 <= bounds.west < bounds.east <= 180):
        parser.error("--bbox는 남쪽 위도, 서쪽 경도, 북쪽 위도, 동쪽 경도 순서입니다.")
    if args.output.suffix.lower() != ".json" or args.output.name.lower().endswith(".report.json"):
        parser.error("--output에는 시나리오 JSON 파일 이름을 지정하세요.")
    output_path = EXTRACTED / args.output if args.output.parent == Path(".") else args.output
    report_path = output_path.with_suffix(".report.json")
    if output_path.exists() or report_path.exists():
        parser.error("출력 파일이 이미 있습니다. 새 출력 경로를 지정하세요.")
    try:
        nodes, ways = read_osm(args.osm, bounds, args.endpoint)
        scenario, report = (convert if args.grid else convert_geographic)(nodes, ways, bounds)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        created = []
        try:
            for path, data in ((report_path, report), (output_path, scenario)):
                body = json.dumps(data, ensure_ascii=False, indent=2) + "\n"
                with path.open("x", encoding="utf-8") as output:
                    created.append(path)
                    output.write(body)
        except OSError:
            for path in reversed(created):
                path.unlink(missing_ok=True)
            raise
    except URLError as error:
        parser.exit(1, f"Overpass에서 데이터를 가져오지 못했습니다. {error}\n")
    except (OSError, ValueError, KeyError, TypeError, ElementTree.ParseError) as error:
        parser.exit(1, f"도로망 추출 실패. {error}\n")
    network = scenario.get("geographic", scenario)
    print(f"교차로 {len(report['junctions'])}개, 내부 도로 {len(network['roads'])}개, 출입구 {len(network['ports'])}개")
    print(f"시나리오 {output_path}")
    print(f"추출 보고서 {report_path}")


if __name__ == "__main__":
    main()
