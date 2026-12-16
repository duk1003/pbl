let mapWidth = 900, mapHeight = 650;
const overviewLanePitch = 11.5, detailedLanePitch = 14;
const tileImages = new Map();

function mercator([latitude, longitude]) {
  const lat = Math.max(-85.051129, Math.min(85.051129, latitude)) * Math.PI / 180;
  return {x: (longitude + 180) / 360, y: (1 - Math.asinh(Math.tan(lat)) / Math.PI) / 2};
}

function measuredLine(points) {
  const distances = [0];
  for (let i = 1; i < points.length; i++) {
    distances.push(distances[i - 1] + Math.hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y));
  }
  return {points, distances, length: distances.at(-1)};
}

function along(line, distance, offset = 0) {
  const bounded = Math.max(0, Math.min(distance, line.length));
  const index = line.distances.findIndex((end, i) => i > 0 && end >= bounded);
  const a = line.points[index - 1], b = line.points[index];
  const dx = b.x - a.x, dy = b.y - a.y, length = Math.hypot(dx, dy) || 1;
  const advance = (bounded - line.distances[index - 1]) / length;
  return {x: a.x + advance * dx - dy * offset / length,
    y: a.y + advance * dy + dx * offset / length, angle: Math.atan2(dy, dx)};
}

function geographicView(geometry) {
  const worldEdges = Object.values(geometry.edges).map(line => line.map(mercator));
  const bounds = worldEdges.flat().reduce((b, {x, y}) => [Math.min(b[0], x), Math.min(b[1], y),
    Math.max(b[2], x), Math.max(b[3], y)], [Infinity, Infinity, -Infinity, -Infinity]);
  const [x0, y0, x1, y1] = bounds;
  const inset = geographicInset();
  const baseScale = Math.min(Math.max(120, mapWidth - inset.width - 90) / Math.max(x1 - x0, 1e-8),
    Math.max(120, mapHeight - inset.height - 90) / Math.max(y1 - y0, 1e-8), 256 * 2 ** 20);
  const camera = model.geoCamera ?? {zoom: 1, x: 0, y: 0};
  const scale = baseScale * camera.zoom;
  const left = (x0 + x1) / 2 - (mapWidth / 2 + inset.x + camera.x) / scale;
  const top = (y0 + y1) / 2 - (mapHeight / 2 + inset.y + camera.y) / scale;
  const project = coordinate => {
    const {x, y} = mercator(coordinate);
    return {x: (x - left) * scale, y: (y - top) * scale};
  };
  return {scale, left, top, project};
}

function visibleTiles({scale, left, top}, viewChanged, satellite = false) {
  const level = Math.log2(scale / 256);
  const zoom = Math.max(0, Math.min(19, satellite ? Math.round(level) : Math.floor(level)));
  const count = 2 ** zoom, size = scale / count;
  const tiles = [];
  for (let y = Math.max(0, Math.floor(top * count)); y < Math.min(count, Math.ceil((top + mapHeight / scale) * count)); y++) {
    for (let x = Math.floor(left * count); x < Math.ceil((left + mapWidth / scale) * count); x++) {
      const column = (x % count + count) % count;
      const url = satellite
        ? `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${zoom}/${y}/${column}`
        : `https://tile.openstreetmap.org/${zoom}/${column}/${y}.png`;
      if (!tileImages.has(url)) {
        const image = new Image();
        image.src = url;
        tileImages.set(url, image);
        if (tileImages.size > 120) tileImages.delete(tileImages.keys().next().value);
      }
      const image = tileImages.get(url);
      if (!image.complete) image.addEventListener('load', viewChanged, {once: true});
      tiles.push({image, x: (x / count - left) * scale, y: (y / count - top) * scale, size});
    }
  }
  return tiles;
}

function geographicDrivingDistance(line, segmentSeconds, elapsed) {
  elapsed = Math.max(0, elapsed);
  for (const [segment, duration] of segmentSeconds.entries()) {
    if (duration > 0 && elapsed < duration) {
      const from = line.distances[segment], to = line.distances[segment + 1];
      return from + (to - from) * elapsed / duration;
    }
    elapsed -= duration;
  }
  return line.length;
}

function geographicLaneGroups(frame, incoming, withThrough = false) {
  const byEdge = new Map();
  function members(edge, lane) {
    if (!byEdge.has(edge)) byEdge.set(edge, new Map());
    const lanes = byEdge.get(edge);
    if (!lanes.has(lane)) lanes.set(lane, []);
    return lanes.get(lane);
  }
  for (const [point, arm, lane, vehicles] of frame?.queues ?? []) {
    const edge = incoming[point]?.[arm];
    if (edge) members(edge, lane).push(...vehicles.map(id => ({id, waiting: true})));
  }
  for (const [id, edge, departed, lane] of frame?.transit ?? []) {
    members(edge, lane ?? 0).push({id, departed, waiting: false});
  }
  for (const [edge, track, cars] of withThrough ? frame?.through ?? [] : []) {
    const behind = members(edge, model.geometry.midblock[edge].feeders.indexOf(track));
    behind.push(...cars.map(([id, departed]) => departed === null ? {id, waiting: true} : {id, departed, waiting: false}));
  }
  return byEdge;
}

function geographicLaneOffset(lane, pitch, count = 1, centered = false) {
  return centered ? (lane - (count - 1) / 2) * pitch : 1.5 + (lane + .5) * pitch;
}

function geographicVehiclePositions(groups, edges, segmentTimes, time, detailed, laneOffset) {
  const vehicles = [], extra = [];
  const pitch = detailed ? detailedLanePitch : overviewLanePitch;
  for (const [edge, lanes] of groups) {
    const line = edges[edge];
    const halfLength = Math.max(6, Math.min(detailed ? 12 : 10, line.length * .36));
    const halfWidth = Math.min(detailed ? 5.4 : 4.5, halfLength * .67);
    const margin = Math.min(halfLength + 2, line.length / 2);
    const head = line.length - margin;
    const spacing = halfLength * 2 + 3;
    let hidden = 0, outside = 0;
    for (const [lane, members] of lanes) {
      const offset = laneOffset ? laneOffset(edge, lane, pitch) : geographicLaneOffset(lane, pitch);
      outside = Math.max(outside, offset + pitch);
      let previous = head + spacing;
      for (const member of members) {
        const desired = member.waiting ? head : geographicDrivingDistance(line, segmentTimes[edge], time - member.departed);
        const distance = Math.min(head, Math.max(margin, desired), previous - spacing);
        if (distance < margin - 1e-6) {
          hidden++;
          continue;
        }
        previous = distance;
        vehicles.push({...member, position: {...along(line, distance, offset), halfLength, halfWidth}});
      }
    }
    if (hidden) extra.push({...along(line, line.length / 2, outside), count: hidden});
  }
  return {vehicles, extra};
}

function traceOffsetLine(points, offset) {
  ctx.beginPath();
  for (const [index, point] of points.entries()) {
    const a = points[Math.max(0, index - 1)], b = points[Math.min(index + 1, points.length - 1)];
    const dx = b.x - a.x, dy = b.y - a.y, length = Math.hypot(dx, dy) || 1;
    const x = point.x - dy * offset / length, y = point.y + dx * offset / length;
    if (index === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  }
}

function drawActiveCrosswalk(start, end) {
  ctx.save();
  ctx.beginPath(); ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y);
  ctx.lineCap = 'butt'; ctx.strokeStyle = '#006b62'; ctx.lineWidth = 7; ctx.stroke();
  ctx.strokeStyle = '#fff'; ctx.lineWidth = 4; ctx.setLineDash([3, 3]); ctx.stroke();
  ctx.restore();
}

function showPedestrianStatus(frame) {
  const status = $('pedestrian-status');
  status.hidden = model.scenario.pedestrians !== true;
  if (!status.hidden) {
    status.textContent = `횡단 중 ${frame?.pedestrian_crossings?.length ?? 0}곳 · 보행자 양보 ${frame?.pedestrian_yields?.length ?? 0}대`;
  }
}

function drawGeographicVehicle(id, {x, y, halfWidth, halfLength, angle}) {
  ctx.save(); ctx.translate(x, y); ctx.rotate(angle);
  ctx.fillStyle = vehicleColor(id);
  ctx.strokeStyle = '#263934'; ctx.lineWidth = Math.min(1.8, halfWidth * .6);
  ctx.beginPath(); ctx.roundRect(-halfLength, -halfWidth, 2 * halfLength, 2 * halfWidth, 3.7);
  ctx.stroke(); ctx.fill();
  ctx.strokeStyle = '#fff'; ctx.lineWidth = Math.min(1.15, halfWidth * .38);
  ctx.stroke(); ctx.restore();
  ctx.font = `700 ${Math.min(10, halfWidth * 2)}px system-ui`;
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle'; ctx.fillStyle = '#111';
  const label = /^V\d+$/.test(id) ? id.slice(1) : id.slice(0, 2);
  if (halfLength >= 6) ctx.fillText(label, x, y + .2);
}

function drawGeographicLanes(edges, counts, laneOffset, sources, fullRoadIds) {
  const pitch = detailedLanePitch;
  const approaches = Object.entries(edges).map(([edge, line]) => {
    const count = counts[edge] ?? 1;
    const first = laneOffset(edge, 0, pitch), last = laneOffset(edge, count - 1, pitch);
    return {line, first, last, count, estimated: sources[edge] === 'estimated',
      full: fullRoadIds.has(edge.slice(0, edge.lastIndexOf(':')))};
  });
  ctx.save();
  ctx.lineCap = 'butt';
  for (const {line, first, last, count} of approaches) {
    traceOffsetLine(line.points, (first + last) / 2);
    ctx.strokeStyle = '#fff'; ctx.lineWidth = count * pitch + 2; ctx.stroke();
  }
  for (const {line, first, last, count, full} of approaches) {
    traceOffsetLine(line.points, (first + last) / 2);
    ctx.strokeStyle = full ? '#873b2b' : '#31535a'; ctx.lineWidth = count * pitch; ctx.stroke();
  }
  for (const {line, first, count, estimated} of approaches) {
    ctx.lineWidth = 1.15;
    ctx.setLineDash([6, 5]);
    ctx.strokeStyle = '#e4e7db';
    for (let lane = 1; lane < count; lane++) {
      traceOffsetLine(line.points, first + (lane - .5) * pitch);
      ctx.stroke();
    }
    if (estimated) {
      traceOffsetLine(line.points, first - pitch / 2 + 1);
      ctx.strokeStyle = '#e2bd69'; ctx.stroke();
    }
  }
  ctx.restore();
}

function drawMapScale({scale, top}) {
  const latitude = Math.atan(Math.sinh(Math.PI * (1 - 2 * (top + mapHeight / (2 * scale)))));
  const metersPerPixel = 40075017 * Math.cos(latitude) / scale;
  const limit = 105 * metersPerPixel;
  const magnitude = 10 ** Math.floor(Math.log10(limit));
  const meters = magnitude * ([5, 2, 1].find(value => value * magnitude <= limit) ?? 1);
  const width = meters / metersPerPixel;
  const x = 17, y = mapHeight - 19;
  ctx.fillStyle = '#fffffff0';
  ctx.fillRect(x - 6, y - 23, width + 12, 30);
  ctx.strokeStyle = '#243e40'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(x, y - 4); ctx.lineTo(x, y); ctx.lineTo(x + width, y);
  ctx.lineTo(x + width, y - 4); ctx.stroke();
  ctx.fillStyle = '#243e40'; ctx.font = '600 11px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
  ctx.fillText(meters >= 1000 ? `${meters / 1000} km` : `${meters} m`, x, y - 7);
}

// True-scale drawing for maps that give stop-line setbacks in metres (Bucheon). Lanes, cars and
// queue spacing follow the map scale, with small minimum sizes so they stay visible zoomed out.
const crossingSeconds = 4, exitMetersPerSecond = 30 / 3.6;
const signalColors = {go: '#0BC65B', stop: '#F44336', idle: '#939393'};
let satelliteShown = true;

function pixelsPerMeter({scale, top}) {
  const latitude = Math.atan(Math.sinh(Math.PI * (1 - 2 * (top + mapHeight / (2 * scale)))));
  return scale / (40075017 * Math.cos(latitude));
}

function oppositeEdge(edge) {
  const cut = edge.lastIndexOf(':'), pairs = {forward: 'backward', backward: 'forward', in: 'out', out: 'in'};
  return edge.slice(0, cut + 1) + pairs[edge.slice(cut + 1)];
}

function realScaleLayout(view) {
  const {geometry} = model, network = model.scenario.geographic;
  const meter = pixelsPerMeter(view);
  const pitch = Math.max(3.2, meter * (network.lane_width_m ?? 3));
  const halfLength = Math.max(4, meter * 4.5) / 2;
  const halfWidth = Math.min(pitch * .42, Math.max(2.4, meter * 1.9) / 2);
  const layout = {meter, pitch, halfLength, halfWidth, spacing: Math.max(halfLength * 2 + 1, meter * 6),
    lines: {}, times: {}, counts: {}, startCounts: {}, widening: {}, setbacks: {}, approaches: {}, junctions: []};
  for (const [edge, shape] of Object.entries(geometry.edges)) {
    layout.lines[edge] = measuredLine(shape.map(view.project));
    layout.times[edge] = geometry.travel_seconds[edge];
    layout.counts[edge] = geometry.edge_lane_counts[edge];
    layout.startCounts[edge] = geometry.midblock?.[edge]?.lanes ?? layout.counts[edge];
  }
  for (const [name, port] of Object.entries(network.ports ?? {})) {
    // The simulated stub stays 30 m; the road and its queue are drawn further out.
    const outer = (port.display_shape ?? []).slice(1), stub = port.shape.at(-1);
    const points = [port.shape[0], stub, ...outer].map(view.project);
    layout.lines[name + ':out'] = measuredLine(points);
    layout.lines[name + ':in'] = measuredLine([...points].reverse());
    layout.times[name + ':in'] = [...outer.map(() => 0), ...geometry.travel_seconds[name + ':in']];
    layout.counts[name + ':out'] = layout.startCounts[name + ':out'] = layout.startCounts[name + ':in'];
  }
  for (const [point, edges] of Object.entries(geometry.incoming_edges)) {
    const arms = edges.map((edge, slot) => {
      const line = layout.lines[oppositeEdge(edge)], {angle} = along(line, 0);
      return {edge, slot, line, angle, inside: layout.counts[edge] * pitch, outside: layout.startCounts[oppositeEdge(edge)] * pitch};
    });
    for (const arm of arms) {
      const crossing = arms.filter(other => Math.abs(Math.cos(other.angle - arm.angle)) < .7)
        .map(other => Math.max(other.inside, other.outside));
      arm.setback = Math.max(meter * (network.stop_setback_m[arm.edge] ?? 17), Math.max(0, ...crossing) + pitch * 1.5);
      layout.setbacks[arm.edge] = arm.setback;
      layout.approaches[arm.edge] = {point, slot: arm.slot};
    }
    layout.junctions.push({point, arms: arms.sort((a, b) => a.angle - b.angle)});
  }
  for (const [edge, road] of Object.entries(geometry.midblock ?? {})) {
    // The widened part holds exactly the cars the simulation lets stand in each stop-line lane.
    const head = realHead(layout, edge), start = Math.min(head, layout.setbacks[oppositeEdge(edge)] ?? 0);
    const full = Math.max(start + 1, head - (road.bay_cars - .5) * layout.spacing);
    layout.widening[edge] = {...road, full, taper: Math.max(start, full - Math.max(layout.spacing * 3, meter * 30))};
  }
  return layout;
}

function realHead({lines, setbacks, halfLength}, edge) {
  return lines[edge].length - setbacks[edge] - halfLength - 1;
}

function widenedShare(road, distance) {
  return Math.max(0, Math.min(1, (distance - road.taper) / (road.full - road.taper)));
}

function realLaneOffset(layout, edge, lane, distance) {
  const road = layout.widening[edge];
  const shared = road ? road.feeders[lane] : lane;
  return (shared + .5 + (road ? (lane - shared) * widenedShare(road, distance) : 0)) * layout.pitch;
}

function fillWideningRoad({lines, counts, startCounts, widening, pitch}, edge, margin, color) {
  const line = lines[edge], road = widening[edge];
  const distances = [0, ...line.distances, road.taper, road.full, line.length]
    .filter(distance => distance >= 0 && distance <= line.length).sort((a, b) => a - b);
  const width = distance => startCounts[edge] + (counts[edge] - startCounts[edge]) * widenedShare(road, distance);
  ctx.beginPath();
  for (const distance of distances) {
    const {x, y} = along(line, distance, width(distance) * pitch + margin);
    ctx.lineTo(x, y);
  }
  for (const distance of distances.reverse()) {
    const {x, y} = along(line, distance, -margin);
    ctx.lineTo(x, y);
  }
  ctx.closePath(); ctx.fillStyle = color; ctx.fill();
}

function drawRealRoads(layout, frame, fullRoadIds) {
  const {meter, pitch, lines, counts, setbacks, widening} = layout;
  const strokeLanes = (edge, offset, width, color, dash = []) => {
    traceOffsetLine(lines[edge].points, offset);
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.stroke();
  };
  ctx.save(); ctx.lineCap = 'butt'; ctx.lineJoin = 'round';
  for (const [edge, count] of Object.entries(counts)) {
    const margin = Math.max(1, meter * .6);
    if (widening[edge]) fillWideningRoad(layout, edge, margin, '#c9c6bd');
    else strokeLanes(edge, count * pitch / 2, count * pitch + margin * 2, '#c9c6bd');
  }
  for (const [edge, count] of Object.entries(counts)) {
    const full = fullRoadIds.has(edge.slice(0, edge.lastIndexOf(':')));
    const color = full ? '#57393a' : '#383b3f';
    if (widening[edge]) fillWideningRoad(layout, edge, .25, color);
    else strokeLanes(edge, count * pitch / 2 - .25, count * pitch + .5, color);
  }
  const thin = Math.max(.5, Math.min(1.4, meter * .15));
  for (const [edge, count] of Object.entries(counts)) {
    const road = widening[edge], dash = [Math.max(3, meter * 3), Math.max(4, meter * 5)];
    for (let lane = 1; lane < count; lane++) {
      if (!road) { strokeLanes(edge, lane * pitch, thin, '#ffffff8c', dash); continue; }
      // A line between two shared lanes stays dashed up to the stop line; each added lane starts a solid one.
      const line = lines[edge], shared = road.feeders[lane], added = shared === road.feeders[lane - 1];
      const from = added ? road.full : 0, to = line.length - setbacks[edge];
      const points = [from, ...[...line.distances, road.taper, road.full].filter(value => value > from && value < to), to]
        .sort((a, b) => a - b);
      ctx.beginPath();
      for (const distance of points) {
        const {x, y} = along(line, distance, (shared + (lane - shared) * widenedShare(road, distance)) * pitch);
        ctx.lineTo(x, y);
      }
      ctx.strokeStyle = added ? '#ffffffc8' : '#ffffff8c'; ctx.lineWidth = thin;
      ctx.setLineDash(added ? [] : dash); ctx.stroke();
    }
    strokeLanes(edge, thin, thin * 1.4, '#e8bd4e');
  }
  ctx.setLineDash([]);
  for (const {point, arms} of layout.junctions) {
    ctx.fillStyle = '#383b3f'; ctx.beginPath();
    for (const {line, setback, inside, outside} of arms) {
      const left = along(line, setback, -inside), right = along(line, setback, outside);
      ctx.lineTo(left.x, left.y); ctx.lineTo(right.x, right.y);
    }
    ctx.closePath(); ctx.fill();
    const patterns = model.patterns[point], pattern = patterns[frame?.phases[point]];
    const walking = new Set((frame?.pedestrian_crossings ?? []).filter(([node]) => node === point).map(([, slot]) => slot));
    for (const {edge, slot, line, setback, inside, outside} of arms) {
      const across = (distance, from, to, width, color, dash = []) => {
        const a = along(line, distance, from), b = along(line, distance, to);
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y);
        ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash); ctx.stroke(); ctx.setLineDash([]);
      };
      const stripe = Math.max(1, meter * .5);
      across(setback - meter * 3.5, -inside, outside, Math.max(2, meter * 3.5),
        walking.has(slot) ? '#00e0c6' : '#ffffffb8', [stripe, stripe]);
      across(setback, -inside, 0, Math.max(1, meter * .45), '#ffffff');
      const incoming = lines[edge], lanes = model.approach_lanes[point][slot];
      lanes.forEach((turns, lane) => {
        const offset = (lane + .5) * pitch;
        if (pitch >= 8) {
          const mark = along(incoming, incoming.length - setback - meter * 9, offset);
          ctx.save(); ctx.translate(mark.x, mark.y); ctx.rotate(mark.angle + Math.PI / 2);
          ctx.fillStyle = '#ffffffd0'; ctx.font = `700 ${Math.min(26, pitch * 1.15)}px system-ui`;
          ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
          ctx.fillText(turns.map(turn => ['↰', '↑', '↱'][turn]).join(''), 0, 0, pitch * .95); ctx.restore();
        }
        if (model.scenario.control && turns.length === 1 && turns[0] === 2) return;
        const light = along(incoming, incoming.length - setback + meter * 7.5, offset);
        const state = !pattern ? 'idle' : turns.some(turn => pattern[slot]?.[turn]) ? 'go' : 'stop';
        ctx.beginPath(); ctx.arc(light.x, light.y, Math.max(1.5, Math.min(4.5, pitch * .28)), 0, Math.PI * 2);
        ctx.fillStyle = signalColors[state]; ctx.fill();
      });
    }
  }
  ctx.restore();
}

function departureLanes(step) {
  // Queue position (approach edge and lane) each vehicle left at a step, kept for smooth turns.
  model.departures ??= new Map();
  if (!model.departures.has(step)) {
    const moved = new Set(frameAt(step).moved.map(([id]) => id)), sources = new Map();
    for (const [point, arm, lane, cars] of frameAt(step - 1)?.queues ?? []) {
      const edge = model.geometry.incoming_edges[point][arm];
      for (const id of cars) if (moved.has(id)) sources.set(id, {edge, lane});
    }
    // A car that reaches a green light leaves straight from the road, without queueing first.
    for (const [id, edge, , lane] of frameAt(step - 1)?.transit ?? []) {
      if (moved.has(id)) sources.set(id, {edge, lane: lane ?? 0});
    }
    model.departures.set(step, sources);
  }
  return model.departures.get(step);
}

function curveBetween(from, to, t) {
  const reach = Math.hypot(to.x - from.x, to.y - from.y);
  const ax = Math.cos(from.angle) * reach, ay = Math.sin(from.angle) * reach;
  const bx = Math.cos(to.angle) * reach, by = Math.sin(to.angle) * reach;
  const point = (p, m, q, n) => (2 * t ** 3 - 3 * t ** 2 + 1) * p + (t ** 3 - 2 * t ** 2 + t) * m
    + (3 * t ** 2 - 2 * t ** 3) * q + (t ** 3 - t ** 2) * n;
  const slope = (p, m, q, n) => (6 * t ** 2 - 6 * t) * p + (3 * t ** 2 - 4 * t + 1) * m
    + (6 * t - 6 * t ** 2) * q + (3 * t ** 2 - 2 * t) * n;
  return {x: point(from.x, ax, to.x, bx), y: point(from.y, ay, to.y, by),
    angle: Math.atan2(slope(from.y, ay, to.y, by), slope(from.x, ax, to.x, bx))};
}

function realVehiclePositions(layout, frame, time) {
  const {meter, pitch, halfLength, halfWidth, spacing, lines, times, counts, setbacks, widening} = layout;
  const vehicles = [], extra = [];
  if (!frame) return {vehicles, extra};
  const headOf = edge => realHead(layout, edge);
  const recent = new Map();  // vehicle -> {departed, source} for vehicles still turning
  const exits = [], left = new Set();
  const longestExit = Math.max(0, ...Object.keys(lines).filter(edge => edge.endsWith(':out')).map(edge => lines[edge].length));
  const exitTime = longestExit / (meter * exitMetersPerSecond);
  for (let step = index; step >= 1 && time - frameAt(step).time < Math.max(crossingSeconds, exitTime); step--) {
    const departed = frameAt(step).time, sources = departureLanes(step);
    if (step === index) for (const {edge, lane} of sources.values()) left.add(edge + '#' + lane);
    for (const [id, edge] of frameAt(step).moved) {
      const source = sources.get(id);
      if (source && !recent.has(id)) recent.set(id, {departed, source});
      if (edge.endsWith(':out')) exits.push({id, edge, departed, lane: Math.min(source?.lane ?? 0, counts[edge] - 1)});
    }
  }
  const add = (member, edge, lane, distance, alpha = 1) => {
    const target = along(lines[edge], distance, realLaneOffset(layout, edge, lane, distance));
    const crossing = recent.get(member.id), progress = crossing ? (time - crossing.departed) / crossingSeconds : 1;
    const position = member.departed === crossing?.departed && progress < 1
      ? curveBetween(along(lines[crossing.source.edge], headOf(crossing.source.edge),
        (crossing.source.lane + .5) * pitch), target, Math.max(0, progress)) : target;
    vehicles.push({...member, alpha, position: {...position, halfLength, halfWidth}});
  };
  // Reach the new road as the turn ends, then spread the rest of the drive over it. Cars that left
  // one after another keep their gaps instead of sharing one target.
  const arrivalDistance = ({departed}, from, to, seconds) => {
    const driven = (time - departed - crossingSeconds) / Math.max(.1, seconds - crossingSeconds);
    return from + (to - from) * Math.max(0, Math.min(1, driven));
  };
  const tracks = new Map((frameAt(index - 1)?.through ?? []).flatMap(([, track, cars]) => cars.map(([id]) => [id, track])));
  const groups = geographicLaneGroups(frame, model.geometry.incoming_edges);
  const through = new Map();
  for (const [edge, track, cars] of frame.through ?? []) {
    if (!through.has(edge)) through.set(edge, []);
    through.get(edge).push([track, cars.map(([id, departed]) => departed === null ? {id, waiting: true} : {id, departed, waiting: false})]);
  }
  const settle = Math.max(0, 1 - (time - frame.time));  // a queue closes up over the second after a departure
  for (const edge of new Set([...groups.keys(), ...through.keys()])) {
    if (edge.endsWith(':out')) continue;
    const line = lines[edge], head = headOf(edge), road = widening[edge];
    const entry = halfLength + (edge.endsWith(':in') ? 0 : setbacks[oppositeEdge(edge)]);
    let hidden = 0;
    // Through-lane cars stop one space behind the widened part, where the simulation holds them.
    const gate = road ? road.full - spacing / 2 : 0;
    for (const [lane, members] of groups.get(edge) ?? []) {
      let previous = head - (left.has(edge + '#' + lane) ? spacing * settle : 0) + spacing, queued = false;
      for (const member of members) {
        const turned = !member.waiting && !edge.endsWith(':in') && !road;
        let desired = head;
        if (road && !member.waiting) {
          const driven = (time - member.departed - road.through_seconds) / road.approach_seconds;
          desired = gate + (head - gate) * Math.max(0, Math.min(1, driven));
        } else if (turned) {
          desired = arrivalDistance(member, entry, line.length, times[edge].reduce((sum, seconds) => sum + seconds, 0));
        } else if (!member.waiting) {
          desired = Math.max(entry, geographicDrivingDistance(line, times[edge], time - member.departed));
        }
        queued ||= member.waiting;
        let distance = Math.min(head, desired, previous - spacing);
        if (distance < entry - 1) {
          // Only a queue that fills the road leaves no room; cars still turning are always drawn.
          if (queued && !(turned && time - member.departed < crossingSeconds)) { hidden++; continue; }
          distance = entry;
        }
        previous = distance;
        add(member, edge, lane, distance);
      }
    }
    for (const [track, members] of through.get(edge) ?? []) {
      const forked = (frame.forked ?? []).some(([id, name]) => name === edge && tracks.get(id) === track);
      let previous = gate - (forked ? spacing * settle : 0) + spacing, queued = false;
      for (const member of members) {
        const desired = member.waiting ? gate : arrivalDistance(member, entry, gate, road.through_seconds);
        queued ||= member.waiting;
        let distance = Math.min(gate, desired, previous - spacing);
        if (distance < entry - 1) {
          if (queued && !(!member.waiting && time - member.departed < crossingSeconds)) { hidden++; continue; }
          distance = entry;
        }
        previous = distance;
        add(member, edge, road.feeders.indexOf(track), distance);
      }
    }
    if (hidden) {
      extra.push({...along(line, edge.endsWith(':in') ? 12 : line.length / 2, counts[edge] * pitch + 14), count: hidden});
    }
  }
  for (const {id, edge, departed, lane} of exits) {
    const length = lines[edge].length, entry = setbacks[oppositeEdge(edge)] + halfLength;
    const distance = Math.max(entry, meter * exitMetersPerSecond * Math.max(crossingSeconds, time - departed));
    if (distance < length) add({id, departed, waiting: false}, edge, lane, distance, Math.min(1, (length - distance) / (length * .2)));
  }
  return {vehicles, extra};
}

function drawRealVehicle(id, {x, y, halfWidth, halfLength, angle}, alpha) {
  ctx.save(); ctx.globalAlpha = alpha; ctx.translate(x, y); ctx.rotate(angle);
  const radius = Math.min(halfWidth, halfLength * .35);
  ctx.beginPath(); ctx.roundRect(-halfLength, -halfWidth, 2 * halfLength, 2 * halfWidth, radius);
  ctx.fillStyle = vehicleColor(id); ctx.fill();
  if (halfLength >= 5) {
    ctx.fillStyle = '#1d2226b8';
    ctx.fillRect(halfLength * .18, -halfWidth * .78, halfLength * .3, halfWidth * 1.56);
    ctx.fillRect(-halfLength * .72, -halfWidth * .72, halfLength * .2, halfWidth * 1.44);
  }
  ctx.restore();
}

function drawGeographicLabels(labels) {
  ctx.font = '700 12px "Malgun Gothic", system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
  ctx.fillStyle = '#fff'; ctx.strokeStyle = '#000'; ctx.lineWidth = 3; ctx.lineJoin = 'round';
  for (const {name, x, y} of labels) {
    const labelWidth = ctx.measureText(name).width + 9;
    const left = x + labelWidth + 18 < mapWidth ? x + 13 : x - labelWidth - 13;
    ctx.strokeText(name, left + 4, y - 12); ctx.fillText(name, left + 4, y - 12);
  }
}

function drawHiddenCounts(extra) {
  for (const {x, y, count} of extra) {
    ctx.font = '700 9px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const text = `+${count}`, width = ctx.measureText(text).width + 7;
    ctx.fillStyle = '#000'; ctx.strokeStyle = '#fff'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.roundRect(x - width / 2, y - 6, width, 12, 4); ctx.fill(); ctx.stroke();
    ctx.fillStyle = '#fff'; ctx.fillText(text, x, y);
  }
}

function geographicInset() {
  // Keep a true-scale map clear of the open settings panel and the playback bar.
  if (!model.scenario.geographic?.stop_setback_m) return {x: 0, y: 0, width: 0, height: 0};
  if (model.geoInset?.size !== mapWidth + ':' + mapHeight) {
    const settings = document.querySelector('.settings-panel');
    const left = mapWidth > 760 && settings.open ? settings.getBoundingClientRect().right : 0;
    const bottom = document.querySelector('.playback-panel').getBoundingClientRect().height + 16;
    model.geoInset = {size: mapWidth + ':' + mapHeight, x: left / 2, y: -bottom / 2, width: left, height: bottom};
  }
  return model.geoInset;
}

let mapPaintGeneration = 0;
function drawGeographicMap(animate, surface) {
  const generation = ++mapPaintGeneration;
  const current = model;
  if (surface) {
    ({width: mapWidth, height: mapHeight} = surface);
  } else {
    canvas.style.minWidth = '0';
    canvas.style.aspectRatio = `${mapWidth} / ${mapHeight}`;
    const raster = (canvas.clientWidth || mapWidth) * (devicePixelRatio || 1) / mapWidth;
    canvas.width = Math.max(1, Math.round(mapWidth * raster));
    canvas.height = Math.max(1, Math.round(mapHeight * raster));
  }
  const view = geographicView(model.geometry);
  model.geoView = view;
  const projectLine = points => measuredLine(points.map(view.project));
  const arms = Object.fromEntries(Object.entries(model.geometry.arms).map(([point, lines]) =>
    [point, lines.map(projectLine)]));
  const edges = Object.fromEntries(Object.entries(model.geometry.edges).map(([id, line]) => [id, projectLine(line)]));
  const network = model.scenario.geographic;
  const laneCounts = model.geometry.edge_lane_counts ?? {};
  const laneSources = network.lane_sources ?? {};
  const centered = new Set(network.roads.filter(road => road.oneway).map(road =>
    road.id + (road.oneway > 0 ? ':forward' : ':backward')));
  for (const [name, port] of Object.entries(network.ports ?? {})) {
    if (port.enter === false) centered.add(name + ':out');
    if (port.exit === false) centered.add(name + ':in');
  }
  const laneOffset = (edge, lane, pitch) => geographicLaneOffset(lane, pitch, laneCounts[edge], centered.has(edge));
  const lines = [...network.roads, ...Object.values(network.ports ?? {})].map(road => road.shape.map(view.project));
  const recordedSignals = (network.signal_inventory ?? []).map(view.project);
  const labels = [];
  const labelNames = new Set();
  for (const [node, name] of Object.entries(network.signal_labels ?? {})) {
    if (!arms[node] || labelNames.has(name)) continue;
    labelNames.add(name);
    labels.push({name, ...arms[node][0].points[0]});
  }
  for (const [name, coordinate] of Object.entries(network.place_labels ?? {})) {
    if (!labelNames.has(name)) labels.push({name, ...view.project(coordinate)});
  }
  const detailed = (model.geoCamera?.zoom ?? 1) > 1.6;
  const frame = frameAt(index);
  const fullRoadIds = new Set(frame?.full_roads ?? []);
  const fullLines = network.roads.filter(road => fullRoadIds.has(road.id)).map(road => road.shape.map(view.project));
  const groups = geographicLaneGroups(frame, model.geometry.incoming_edges ?? {}, true);
  const real = network.stop_setback_m ? realScaleLayout(view) : null;
  const satellite = network.basemap === 'satellite' && satelliteShown;
  const moving = animate && timer !== null && !reducedMotion.matches && (real || frame?.transit?.length);
  const interval = playbackInterval();
  const start = performance.now();
  const tiles = visibleTiles(view, () => {
    if (current === model && generation === mapPaintGeneration
        && (!moving || performance.now() - start >= interval)) paint(performance.now());
  }, satellite);

  function paint(now) {
    const ratio = Math.min(1, Math.max(0, (now - start) / interval));
    ctx.setTransform(canvas.width / mapWidth, 0, 0, canvas.height / mapHeight, 0, 0);
    ctx.fillStyle = '#eef0ea';
    ctx.fillRect(0, 0, mapWidth, mapHeight);
    for (const {image, x, y, size} of tiles) {
      if (image.naturalWidth) ctx.drawImage(image, x, y, size + .4, size + .4);
    }
    ctx.fillStyle = satellite ? '#10182026' : '#f7faf666'; ctx.fillRect(0, 0, mapWidth, mapHeight);
    if (real) {
      drawRealRoads(real, frame, fullRoadIds);
      const {vehicles, extra} = realVehiclePositions(real, frame, (frame?.time ?? 0) + (moving ? ratio * model.time_step_seconds : 0));
      for (const vehicle of vehicles) drawRealVehicle(vehicle.id, vehicle.position, vehicle.alpha);
      geographicHitboxes = vehicles;
      updateVehicleTooltip();
      drawHiddenCounts(extra);
      drawGeographicLabels(labels);
      if (moving && ratio < 1 && timer !== null) animation = requestAnimationFrame(paint);
      drawMapScale(view);
      return;
    }
    ctx.lineJoin = ctx.lineCap = 'round';
    if (detailed) {
      drawGeographicLanes(edges, laneCounts, laneOffset, laneSources, fullRoadIds);
    } else {
      ctx.beginPath();
      for (const points of lines) {
        ctx.moveTo(points[0].x, points[0].y);
        for (const {x, y} of points.slice(1)) ctx.lineTo(x, y);
      }
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 9; ctx.stroke();
      ctx.strokeStyle = '#295b61'; ctx.lineWidth = 6; ctx.stroke();
      ctx.strokeStyle = '#77acaa'; ctx.lineWidth = 1.5; ctx.stroke();
      if (fullLines.length) {
        ctx.beginPath();
        for (const points of fullLines) {
          ctx.moveTo(points[0].x, points[0].y);
          for (const {x, y} of points.slice(1)) ctx.lineTo(x, y);
        }
        ctx.strokeStyle = '#b8462b'; ctx.lineWidth = 6; ctx.stroke();
      }
    }
    for (const [point, slot] of frame?.pedestrian_crossings ?? []) {
      const line = arms[point][slot];
      const distance = Math.min(detailed ? 21 : 15, line.length * .35);
      const half = detailed ? 17 : 9;
      drawActiveCrosswalk(along(line, distance, -half), along(line, distance, half));
    }
    for (const {x, y} of recordedSignals) {
      ctx.fillStyle = '#7253a4'; ctx.strokeStyle = '#fff'; ctx.lineWidth = 1;
      const radius = detailed ? 4.5 : 3.4;
      ctx.beginPath(); ctx.moveTo(x, y - radius); ctx.lineTo(x + radius, y);
      ctx.lineTo(x, y + radius); ctx.lineTo(x - radius, y); ctx.closePath(); ctx.fill(); ctx.stroke();
    }
    for (const [point, approaches] of Object.entries(arms)) {
      const {x, y} = approaches[0].points[0];
      const patterns = model.patterns[point];
      ctx.fillStyle = patterns.length ? '#203437' : '#477477';
      ctx.beginPath(); ctx.arc(x, y, patterns.length ? 5.8 : 2.6, 0, Math.PI * 2); ctx.fill();
      if (patterns.length) {
        ctx.strokeStyle = '#fff'; ctx.lineWidth = 1.6; ctx.stroke();
      }
      if (point === model.geoCamera?.junction) {
        ctx.strokeStyle = '#f5bf3c'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(x, y, 10, 0, Math.PI * 2); ctx.stroke();
      }
      const pattern = patterns[frame?.phases[point]];
      for (const [slot, line] of approaches.entries()) {
        const edge = model.geometry.incoming_edges?.[point]?.[slot];
        const lanes = model.approach_lanes[point][slot];
        if (!lanes.length || (!patterns.length && !detailed)) continue;
        const shownLanes = detailed ? lanes : [[...new Set(lanes.flat())]];
        shownLanes.forEach((turns, lane) => {
          const offset = -laneOffset(edge, lane, detailed ? detailedLanePitch : overviewLanePitch);
          const stop = Math.min(detailed ? 13 : 11, line.length * .34);
          if (patterns.length) {
            const light = along(line, stop, offset);
            const allowed = turns.some(turn => pattern?.[slot]?.[turn]);
            const freeRight = model.scenario.control && turns.length === 1 && turns[0] === 2;
            ctx.fillStyle = !pattern || freeRight || !turns.length ? '#829599' : allowed ? '#00805a' : '#c43d43';
            ctx.strokeStyle = '#fff'; ctx.lineWidth = .9;
            ctx.beginPath(); ctx.arc(light.x, light.y, detailed ? Math.min(2.8, 8 / lanes.length) : 3.3,
              0, Math.PI * 2); ctx.fill(); ctx.stroke();
          }
          if (detailed && (laneSources[edge] === 'osm_roles' ||
              (!laneSources[edge] && model.scenario.edge_lanes?.[edge]))) {
            const mark = along(line, Math.min(24, stop + line.length * .2), offset);
            ctx.save(); ctx.translate(mark.x, mark.y); ctx.rotate(mark.angle + Math.PI / 2);
            ctx.fillStyle = '#fff'; ctx.font = '6px system-ui'; ctx.textAlign = 'center';
            ctx.fillText(turns.map(turn => ['↰', '↑', '↱'][turn]).join(''), 0, 0); ctx.restore();
          }
        });
      }
    }
    drawGeographicLabels(labels);
    const time = (frame?.time ?? 0) + (moving ? ratio * model.time_step_seconds : 0);
    const {vehicles, extra} = geographicVehiclePositions(groups, edges, model.geometry.travel_seconds, time, detailed, laneOffset);
    for (const vehicle of vehicles) drawGeographicVehicle(vehicle.id, vehicle.position);
    geographicHitboxes = vehicles;
    updateVehicleTooltip();
    drawHiddenCounts(extra);
    if (moving && ratio < 1 && timer !== null) animation = requestAnimationFrame(paint);
    drawMapScale(view);
  }
  paint(start);
}

function zoomGeographic(factor, anchorX = mapWidth / 2, anchorY = mapHeight / 2) {
  if (!model?.geometry) return;
  const camera = model.geoCamera ?? {zoom: 1, x: 0, y: 0};
  const zoom = Math.max(.65, Math.min(8, factor ? camera.zoom * factor : 1));
  const scale = zoom / camera.zoom;
  if (!factor) model.geoInset = null;
  const inset = geographicInset();
  const dx = anchorX - mapWidth / 2 - inset.x, dy = anchorY - mapHeight / 2 - inset.y;
  model.geoCamera = {zoom, x: factor ? dx + (camera.x - dx) * scale : 0,
    y: factor ? dy + (camera.y - dy) * scale : 0};
  if (factor && camera.junction) model.geoCamera.junction = camera.junction;
  drawMap(timer !== null);
}

function junctionAt(geometry, view, bounds, clientX, clientY, radius) {
  let limit = radius, nearest = null;
  for (const [id, arms] of Object.entries(geometry.arms)) {
    const point = view.project(arms[0][0]);
    const x = bounds.left + point.x * bounds.width / mapWidth;
    const y = bounds.top + point.y * bounds.height / mapHeight;
    const distance = Math.hypot(x - clientX, y - clientY);
    if (distance < limit) {
      limit = distance;
      nearest = {id, ...point};
    }
  }
  return nearest;
}

function focusGeographicJunction(point) {
  const camera = model.geoCamera ?? {zoom: 1, x: 0, y: 0};
  const zoom = Math.max(model.scenario.geographic.stop_setback_m ? 5 : 3.4, camera.zoom);
  const factor = zoom / camera.zoom, inset = geographicInset();
  model.geoCamera = {zoom, x: (mapWidth / 2 + inset.x + camera.x - point.x) * factor,
    y: (mapHeight / 2 + inset.y + camera.y - point.y) * factor, junction: point.id};
  drawMap(timer !== null);
}

function showBasemap() {
  const available = model?.scenario.geographic?.basemap === 'satellite';
  $('geo-basemap').hidden = !available;
  $('geo-basemap').textContent = satelliteShown ? '일반 지도' : '위성사진';
  $('imagery-credit').hidden = !available || !satelliteShown;
}

function bindGeographicMap() {
  $('geo-zoom-in').onclick = () => zoomGeographic(1.5);
  $('geo-zoom-out').onclick = () => zoomGeographic(1 / 1.5);
  $('geo-fit').onclick = () => zoomGeographic();
  $('geo-basemap').onclick = () => { satelliteShown = !satelliteShown; showBasemap(); drawMap(timer !== null); };
  let drag;
  canvas.addEventListener('pointerdown', event => {
    if (!model?.geometry || drag || event.button !== 0) return;
    drag = {id: event.pointerId, x: event.clientX, y: event.clientY, moved: false};
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener('pointermove', event => {
    if (!model?.geometry) return;
    if (!drag) {
      const point = junctionAt(model.geometry, model.geoView, canvas.getBoundingClientRect(),
        event.clientX, event.clientY, 14);
      canvas.classList.toggle('junction-target', Boolean(point));
      return;
    }
    if (drag.id !== event.pointerId) return;
    const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
    if (!drag.moved && Math.hypot(dx, dy) < 5) return;
    drag.moved = true;
    const scaleX = mapWidth / canvas.clientWidth, scaleY = mapHeight / canvas.clientHeight;
    const camera = model.geoCamera ??= {zoom: 1, x: 0, y: 0};
    camera.x += dx * scaleX;
    camera.y += dy * scaleY;
    drag.x = event.clientX; drag.y = event.clientY;
    drawMap(timer !== null);
  });
  canvas.addEventListener('pointerup', event => {
    if (drag?.id !== event.pointerId) return;
    const wasClick = !drag.moved && Math.hypot(event.clientX - drag.x, event.clientY - drag.y) < 5;
    drag = null;
    if (!model?.geometry || !wasClick) return;
    const point = junctionAt(model.geometry, model.geoView, canvas.getBoundingClientRect(),
      event.clientX, event.clientY, event.pointerType === 'touch' ? 23 : 14);
    if (point) focusGeographicJunction(point);
  });
  canvas.addEventListener('lostpointercapture', () => { drag = null; });
  canvas.addEventListener('pointerleave', () => canvas.classList.remove('junction-target'));
}
