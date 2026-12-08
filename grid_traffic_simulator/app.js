const $ = id => document.getElementById(id);
const canvas = $('map');
const ctx = canvas.getContext('2d');
const directions = [[1, 0], [0, -1], [-1, 0], [0, 1]];
const stride = 184, margin = 96, roadHalf = 27, shownPerLane = 4;
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const playbackDelay = 760, laneKeys = ['L', 'S', 'R', 'LS'];
const clockNumber = new Intl.NumberFormat('ko-KR', {maximumFractionDigits: 2});
const policyLabels = {fifo: 'FIFO', greedy: 'Greedy', round_robin: '고정 순환',
  max_pressure: 'Max Pressure (용량 고려)'};
let model = null, index = 0, timer = null, animation = 0;
let networkEdited = false, scenarioBusy = false;

function center(point) {
  const [row, col] = point.split(',').map(Number);
  return {x: margin + col * stride, y: margin + row * stride};
}

function approach(point, direction, distance, offset) {
  const [dx, dy] = directions[direction], {x, y} = center(point);
  return {x: x + dx * distance + dy * offset, y: y + dy * distance - dx * offset};
}

function boundary(id) {
  return model.ports[id];
}

function armLength(arm) {
  if (typeof arm === 'number') return arm * stride / 2;
  return model.scenario.roads || arm.includes(':') ? stride / 2 - 4 : margin;
}

function laneLayout(point, direction) {
  return model.approach_lanes?.[point]?.[direction] ?? model.lane_kinds;
}

function laneOffset(point, direction, slot) {
  return (slot + .5) * roadHalf / laneLayout(point, direction).length;
}

function boardSize() {
  return {width: 2 * margin + (model.cols - 1) * stride, height: 2 * margin + (model.rows - 1) * stride};
}

function frameAt(step) {
  return model.frames[step - 1];
}

function playbackInterval() {
  return model?.time_step_seconds ? model.time_step_seconds * 1000 / Number($('geo-playback-rate').value) : playbackDelay;
}

function queuePositions(frame) {
  const positions = new Map();
  for (const [point, direction, slot, cars] of frame?.queues ?? []) {
    cars.slice(0, shownPerLane).forEach((id, rank) => {
      positions.set(id, {...approach(point, direction, 46 + rank * 13, laneOffset(point, direction, slot)),
        point, laneCount: laneLayout(point, direction).length, angle: (direction % 2) * Math.PI / 2});
    });
  }
  return positions;
}

function drawRoads(width, height, frame) {
  ctx.fillStyle = '#dce7d6';
  ctx.fillRect(0, 0, width, height);
  for (const [point, arms] of Object.entries(model.arms)) {
    const origin = center(point);
    for (const [direction, arm] of arms.entries()) {
      if (arm === null) continue;
      const extent = armLength(arm), end = approach(point, direction, extent, 0);
      ctx.strokeStyle = '#465456'; ctx.lineWidth = 2 * roadHalf;
      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(end.x, end.y); ctx.stroke();
    }
  }
  for (const [point, arms] of Object.entries(model.arms)) {
    for (const [direction, arm] of arms.entries()) {
      if (arm === null) continue;
      const extent = armLength(arm);
      const incoming = laneLayout(point, direction).length;
      let outgoing = incoming;
      if (typeof arm === 'number') {
        const [row, col] = point.split(',').map(Number), [dx, dy] = directions[direction];
        const next = [row + dy * arm, col + dx * arm].join(',');
        outgoing = laneLayout(next, (direction + 2) % 4).length;
      }
      const offsets = [0];
      for (let slot = 1; slot < incoming; slot++) offsets.push(slot * roadHalf / incoming);
      for (let slot = 1; slot < outgoing; slot++) offsets.push(-slot * roadHalf / outgoing);
      for (const offset of offsets) {
        const start = approach(point, direction, roadHalf, offset);
        const end = approach(point, direction, extent, offset);
        ctx.strokeStyle = offset === 0 ? '#debc73' : '#a5b0ae'; ctx.lineWidth = .8;
        ctx.setLineDash(offset === 0 ? [] : [6, 6]);
        ctx.beginPath(); ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y); ctx.stroke();
      }
    }
  }
  ctx.setLineDash([]);
  for (const [point, patterns] of Object.entries(model.patterns)) {
    const {x, y} = center(point);
    ctx.fillStyle = '#465456';
    ctx.fillRect(x - roadHalf, y - roadHalf, 2 * roadHalf, 2 * roadHalf);
    ctx.font = '600 11px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    ctx.fillStyle = '#26463f'; ctx.fillText(point, x + 32, y - 35);
    const pattern = frame ? patterns[frame.phases[point]] : null;
    for (const [direction, arm] of model.arms[point].entries()) {
      if (arm === null) continue;
      const start = approach(point, direction, 30, 0);
      const end = approach(point, direction, 30, roadHalf);
      ctx.beginPath();
      ctx.strokeStyle = '#dae1dc';
      ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y); ctx.stroke();
      const lanes = laneLayout(point, direction), laneWidth = roadHalf / lanes.length;
      for (const [slot, movements] of lanes.entries()) {
        const mark = movements.map(movement => ['↰', '↑', '↱'][movement]).join('') || '–';
        const offset = laneOffset(point, direction, slot);
        const marker = approach(point, direction, 58, offset);
        ctx.save(); ctx.translate(marker.x, marker.y); ctx.rotate((direction + 1) * -Math.PI / 2);
        ctx.font = '600 ' + Math.min(9, laneWidth) + 'px system-ui'; ctx.textAlign = 'center';
        ctx.fillStyle = '#c0cdca'; ctx.fillText(mark, 0, 0, laneWidth); ctx.restore();
        if (!movements.length || (model.scenario.control && movements.length === 1 && movements[0] === 2)) continue;
        const light = approach(point, direction, 36, offset);
        const permitted = pattern && movements.some(movement => pattern[direction][movement]);
        const color = !pattern ? '#8a9693' : permitted ? '#79eda9' : '#f78679';
        ctx.beginPath(); ctx.arc(light.x, light.y, Math.min(2.55, laneWidth * .35), 0, Math.PI * 2);
        ctx.fillStyle = color; ctx.fill();
      }
      if (typeof arm === 'string') {
        const tag = approach(point, direction, armLength(arm) - 17, -roadHalf - 13);
        ctx.textAlign = 'center'; ctx.fillStyle = '#31574a';
        ctx.fillText(arm, tag.x, tag.y);
      }
    }
  }
  for (const [point, direction, slot, cars] of frame?.queues ?? []) {
    if (cars.length <= shownPerLane) continue;
    const pos = approach(point, direction, 46 + shownPerLane * 13, laneOffset(point, direction, slot));
    ctx.font = '700 8px system-ui'; ctx.textAlign = 'center';
    ctx.fillStyle = '#fff'; ctx.fillText('+' + (cars.length - shownPerLane), pos.x, pos.y);
  }
  for (const [point, slot] of frame?.pedestrian_crossings ?? []) {
    drawActiveCrosswalk(approach(point, slot, 40, -roadHalf), approach(point, slot, 40, roadHalf));
  }
  drawRoadCapacities(frame);
}

function drawRoadCapacities(frame) {
  const limitedRoads = model.roads.filter(road => road.length === 3);
  if (!limitedRoads.length) return;
  const occupancy = new Map();
  for (const [point, direction, , cars] of frame?.queues ?? []) {
    const key = point + ':' + direction;
    occupancy.set(key, (occupancy.get(key) ?? 0) + cars.length);
  }
  ctx.font = '600 11px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  for (const [a, b, limit] of limitedRoads) {
    const horizontal = a[0] === b[0], direction = horizontal ? 0 : 3;
    const count = (occupancy.get(a + ':' + direction) ?? 0) +
      (occupancy.get(b + ':' + ((direction + 2) % 4)) ?? 0);
    const start = center(a.join(',')), end = center(b.join(','));
    const x = (start.x + end.x) / 2 + (horizontal ? 0 : roadHalf + 25);
    const y = (start.y + end.y) / 2 - (horizontal ? roadHalf + 11 : 0);
    const label = count + ' / ' + limit + '대';
    const width = ctx.measureText(label).width + 10;
    ctx.fillStyle = count >= limit ? '#f6d6cd' : '#f4faf1';
    ctx.fillRect(x - width / 2, y - 8, width, 16);
    ctx.fillStyle = count >= limit ? '#862e25' : '#26463f';
    ctx.fillText(label, x, y);
  }
}

function car(id, position, blocked) {
  const {x, y} = position;
  const half = Math.min(4, roadHalf / model.lane_kinds.length * .42);
  const length = 5.5;
  ctx.save(); ctx.translate(x, y); ctx.rotate(position.angle ?? 0);
  ctx.fillStyle = blocked ? '#a93253' : '#f1bc61';
  ctx.strokeStyle = '#263934'; ctx.lineWidth = 0.9;
  ctx.beginPath(); ctx.roundRect(-length, -half, 2 * length, 2 * half, Math.min(half, 2.5));
  ctx.fill();
  ctx.stroke();
  ctx.restore();
  ctx.font = '700 6.8px system-ui';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillStyle = blocked ? '#fff' : '#212922';
  ctx.fillText(id.slice(0, 2), x, y + .2);
}

function interpolate(from, to, via, time) {
  const first = 1 - time;
  if (!via) return {x: first * from.x + time * to.x, y: first * from.y + time * to.y};
  return {
    x: first * first * from.x + 2 * first * time * via.x + time * time * to.x,
    y: first * first * from.y + 2 * first * time * via.y + time * time * to.y
  };
}

function drawMap(animate = false) {
  if (!model) return;
  cancelAnimationFrame(animation);
  canvas.classList.toggle('geographic-map', Boolean(model.geometry));
  if (model.geometry) {
    drawGeographicMap(animate);
    return;
  }
  const {width, height} = boardSize();
  canvas.style.minWidth = model.cols * 112 + 'px';
  canvas.style.aspectRatio = width + ' / ' + height;
  const raster = Math.min((canvas.clientWidth || width) * (devicePixelRatio || 1) / width, 8192 / Math.max(width, height));
  canvas.width = Math.max(1, Math.round(width * raster));
  canvas.height = Math.max(1, Math.round(height * raster));
  const frame = frameAt(index), previous = frameAt(index - 1);
  const after = queuePositions(frame), before = queuePositions(previous);
  const blocked = new Set([...(frame?.blocked ?? []), ...(frame?.yielded ?? [])].map(([id]) => id));
  const moved = new Map(frame?.moved ?? []);
  const motion = new Map();
  if (animate && !reducedMotion.matches) {
    for (const [id, edge] of moved) {
      const origin = model.starts.get(id);
      if (!before.has(id) && origin) {
        const [point, direction] = boundary(origin);
        before.set(id, {...approach(point, direction, armLength(origin) - 10, 13.5), point});
      }
      let target = after.get(id);
      if (edge.endsWith(':out')) {
        const port = edge.slice(0, -4);
        const [point, direction] = boundary(port);
        target = approach(point, direction, armLength(port) + 5, -13.5);
      }
      const from = before.get(id);
      if (from && target) motion.set(id, {from, target, via: center(from.point)});
    }
  }
  const start = performance.now();
  function paint(now) {
    const t = Math.min(1, Math.max(0, (now - start) / 510));
    ctx.setTransform(canvas.width / width, 0, 0, canvas.height / height, 0, 0);
    drawRoads(width, height, frame);
    for (const [id, location] of after) {
      if (motion.has(id) && t < 1) continue;
      const from = before.get(id);
      const pos = motion.size && from && t < 1
        ? {...interpolate(from, location, null, t), angle: location.angle} : location;
      car(id, pos, blocked.has(id));
    }
    if (t < 1 && motion.size) {
      for (const [id, {from, target, via}] of motion) {
        const pos = interpolate(from, target, via, t);
        const next = interpolate(from, target, via, Math.min(1, t + 0.02));
        car(id, {...pos, angle: Math.atan2(next.y - pos.y, next.x - pos.x)}, false);
      }
      animation = requestAnimationFrame(paint);
    }
  }
  paint(start);
}

function showEvents(frame) {
  const box = $('events');
  box.replaceChildren();
  const events = [
    ['진입', frame?.spawned ?? []],
    ['이동', (frame?.moved ?? []).map(([id, edge]) => id + ' · ' + edge.replace(':out', ' 출구'))],
    ['다음 차로 만차', (frame?.blocked ?? []).map(([id, edge]) => id + ' · ' + edge), 'blocked'],
    [model?.geometry ? '교차로 양보' : '우회전 양보',
      (frame?.yielded ?? []).map(([id, edge]) => id + ' · ' + edge), 'blocked'],
    ['도착', frame?.arrived ?? []]
  ];
  for (const [label, lines, className] of events) {
    if (!lines.length) continue;
    const heading = document.createElement('strong');
    heading.textContent = label;
    if (className) heading.className = className;
    const list = document.createElement('ul');
    for (const line of lines) {
      const item = document.createElement('li');
      item.textContent = line;
      list.append(item);
    }
    box.append(heading, list);
  }
  if (!box.children.length) {
    const empty = document.createElement('p');
    empty.textContent = index ? '현재 시각에 기록된 차량 이벤트가 없습니다.' : '재생하면 차량 이동이 표시됩니다.';
    box.append(empty);
  }
}

function showStep(step, animate = false) {
  index = step;
  const frame = frameAt(index);
  const total = model.frames.length;
  const finished = index === total;
  const seconds = model.time_step_seconds;
  const clock = value => clockNumber.format(value) + '초';
  $('clock').textContent = frame ? '시각 ' + (seconds ? clock(frame.time) : frame.time) : '시작 전';
  $('state').textContent = finished ? (model.summary.complete ? '완료' : seconds ? '시간 한도 도달' : '단계 한도 도달') :
    index ? '진행 중' : '재생 준비';
  $('state').classList.toggle('warning', finished && !model.summary.complete);
  $('arrived').textContent = (frame?.visited ?? 0) + ' / ' + model.summary.total + '대';
  $('queued').textContent = (frame?.queued ?? 0) + '대';
  $('pending').textContent = (frame?.pending ?? model.summary.total) + '대';
  $('travel').textContent = frame?.meanTravel == null ? '—' : frame.meanTravel.toFixed(2) + (seconds ? '초' : '');
  $('step-label').textContent = seconds ? clock(frame?.time ?? 0) + ' / ' + clock(model.summary.last_tick_time ?? 0) :
    index + ' / ' + total;
  $('seek').max = total; $('seek').value = index; $('seek').disabled = !total;
  $('previous').disabled = index === 0;
  $('next').disabled = finished;
  $('reset').disabled = index === 0;
  $('play').disabled = !total;
  showPedestrianStatus(frame);
  showEvents(frame);
  drawMap(animate);
}

function stop() {
  clearInterval(timer);
  timer = null;
  cancelAnimationFrame(animation);
  $('play').textContent = '자동 재생';
}

function advance() {
  if (index >= model.frames.length) return;
  showStep(index + 1, true);
  if (index === model.frames.length) stop();
}

function parseScenario(raw) {
  if (!raw.trim()) throw new Error('시나리오 JSON을 입력하세요.');
  let scenario;
  try { scenario = JSON.parse(raw); }
  catch { throw new Error('시나리오의 JSON 형식을 확인하세요.'); }
  if (!scenario || typeof scenario !== 'object' || Array.isArray(scenario)) throw new Error('시나리오는 JSON 객체여야 합니다.');
  return scenario;
}

function readScenario() {
  return parseScenario($('scenario').value);
}

function updatePorts(entries, exits = entries) {
  for (const [id, ports] of [['vehicle-start', entries], ['vehicle-destination', exits]]) {
    const select = $(id), previous = select.value;
    select.replaceChildren(...ports.map(port => {
      const option = document.createElement('option');
      option.value = option.textContent = port;
      return option;
    }));
    select.value = ports.includes(previous) ? previous :
      (id === 'vehicle-start' ? ports[0] : ports.find(port => port !== $('vehicle-start').value) ?? ports[0]) ?? '';
  }
  $('add-vehicle').disabled = scenarioBusy || !entries.length || !exits.length;
}

function readLines(id, parse) {
  return $(id).value.split(/\r?\n/).flatMap((line, index) => {
    if (!line.trim()) return [];
    try { return [parse(line.trim())]; }
    catch (error) {
      const label = id === 'roads' ? '도로' : '출입구';
      throw new Error(label + ' ' + (index + 1) + '번째 줄. ' + error.message);
    }
  });
}

function readPorts() {
  const names = new Set();
  return Object.fromEntries(readLines('ports', line => {
    const match = /^(\S+)\s+(\d+)\s*,\s*(\d+)\s+([ENWS])$/i.exec(line);
    if (!match) throw new Error('이름 행,열 방향 형식으로 입력하세요.');
    const [, name, row, col, side] = match;
    if (names.has(name)) throw new Error('출입구 이름이 중복됩니다.');
    names.add(name);
    return [name, [...readCoordinates(row, col), side.toUpperCase()]];
  }));
}

function readCoordinates(...values) {
  const point = values.map(Number);
  if (!point.every(Number.isSafeInteger)) throw new Error('좌표가 너무 큽니다.');
  return point;
}

function readDraft() {
  const scenario = readScenario();
  if (!networkEdited || scenario.geographic) return {scenario, raw: $('scenario').value};
  scenario.roads = readLines('roads', line => {
    const match = /^(\d+)\s*,\s*(\d+)\s*-\s*(\d+)\s*,\s*(\d+)(?:\s*\|\s*(\d+))?$/.exec(line);
    if (!match) throw new Error('행,열 - 행,열 또는 행,열 - 행,열 | 최대 차량 수 형식으로 입력하세요.');
    const road = [readCoordinates(match[1], match[2]), readCoordinates(match[3], match[4])];
    if (match[5] !== undefined) {
      const limit = Number(match[5]);
      if (!Number.isSafeInteger(limit) || limit < 1) throw new Error('최대 차량 수는 양의 정수여야 합니다.');
      road.push(limit);
    }
    return road;
  });
  scenario.ports = readPorts();
  for (const key of ['rows', 'cols', 'layout']) delete scenario[key];
  const selected = new Set([
    ...scenario.roads.flatMap(([a, b]) => [a.join(','), b.join(',')]),
    ...Object.values(scenario.ports).map(([row, col]) => row + ',' + col)
  ]);
  const edges = new Set(scenario.roads.flatMap(([a, b]) => [a + '->' + b, b + '->' + a]));
  for (const key of Object.keys(scenario.intersections ?? {})) {
    if (!selected.has(key)) delete scenario.intersections[key];
  }
  for (const edge of Object.keys(scenario.edge_capacities ?? {})) {
    if (!edges.has(edge)) delete scenario.edge_capacities[edge];
  }
  const portEntries = new Set(Object.keys(scenario.ports).map(name => name + ':in'));
  for (const edge of Object.keys(scenario.edge_lanes ?? {})) {
    if (!edges.has(edge) && !portEntries.has(edge)) delete scenario.edge_lanes[edge];
  }
  return {scenario, raw: JSON.stringify(scenario, null, 2)};
}

function syncSettings(scenario, data) {
  $('pedestrians').checked = scenario.pedestrians === true;
  $('grid-inputs').hidden = Boolean(scenario.geographic);
  $('geographic-tools').hidden = !data?.geometry;
  $('map-attribution').hidden = !data?.geometry;
  $('geo-road-legend').hidden = !data?.geometry;
  $('geo-full-road-legend').hidden = !data?.road_capacities;
  $('geo-estimated-lanes').hidden = !data?.geometry ||
    !Object.values(scenario.geographic?.lane_sources ?? {}).includes('estimated');
  $('geo-rate-control').hidden = !data?.time_step_seconds;
  $('peak-queue').hidden = !data?.time_step_seconds || !data.peakQueueStep;
  $('waiting-legend').textContent = data?.geometry ? '대기 차량' : '만차·양보 대기';
  $('moving-legend').textContent = data?.geometry ? '이동 차량' : '차량';
  $('vehicle-time-label').textContent = scenario.geographic ? '진입 시각 (초)' : '진입 시각';
  $('map-heading').closest('.map-panel').classList.toggle('geographic-panel', Boolean(data?.geometry));
  $('signal-inventory-legend').hidden = !data?.geometry || !scenario.geographic?.signal_inventory?.length;
  const roads = scenario.roads ?? data?.roads ?? [];
  const ports = scenario.ports ?? (scenario.roads === undefined ? data?.explicit_ports : undefined) ?? {};
  $('roads').value = roads.map(([a, b, limit]) => a + ' - ' + b +
    (limit === undefined ? '' : ' | ' + limit)).join('\n');
  $('ports').value = Object.entries(ports).map(([name, [row, col, side]]) =>
    name + ' ' + row + ',' + col + ' ' + side).join('\n');
  networkEdited = false;
  $('policy').value = scenario.control?.policy ?? 'preset';
  $('pattern').value = scenario.control?.pattern ?? 'straight_first';
  $('first').value = scenario.geographic ? (scenario.control?.first_seconds ?? scenario.control?.first ?? 10) :
    (scenario.control?.first ?? 1);
  $('second').value = scenario.geographic ? (scenario.control?.second_seconds ?? scenario.control?.second ?? 6) :
    (scenario.control?.second ?? 1);
  $('geo-green').value = scenario.control?.green_seconds ?? 12;
  $('geo-clearance').value = scenario.control?.all_red_seconds ?? 2;
  showPatternSettings(Boolean(scenario.geographic));
  for (const lane of laneKeys) $('lanes-' + lane).value = scenario.lane_counts?.[lane] ?? (lane === 'LS' ? 0 : 1);
  const laneLayouts = Object.keys(scenario.edge_lanes ?? {}).length;
  $('layout-note').textContent = laneLayouts ? `진입 방향 ${laneLayouts}곳에 개별 차로 구성을 적용합니다.` :
    scenario.map_source ? '이 지도는 기본 차로 구성을 사용합니다.' : '';
  const geoPorts = Object.entries(scenario.geographic?.ports ?? {});
  if (scenario.geographic) {
    updatePorts(data?.entry_ports ?? geoPorts.filter(([, p]) => p.enter !== false).map(([name]) => name),
      data?.exit_ports ?? geoPorts.filter(([, p]) => p.exit !== false).map(([name]) => name));
  } else updatePorts(Object.keys(data?.ports ?? ports));
}

function showPatternSettings(geographic = false) {
  $('pattern-settings').hidden = $('policy').value === 'preset';
  $('pattern').options[0].textContent = geographic ? '직진·좌회전 동시' : '패턴 없음';
  const pattern = $('pattern').value;
  const noPattern = pattern === 'none', combinedOnly = pattern === 'combined_only';
  $('pattern-timing').hidden = noPattern;
  $('first-label').textContent = (combinedOnly ? '동시 신호 길이' : '첫 구간') + (geographic ? ' (초)' : '');
  $('second-label').textContent = '둘째 구간' + (geographic ? ' (초)' : '');
  for (const key of ['first', 'second']) {
    $(key).min = geographic ? 0.1 : 1;
    $(key).max = geographic ? 300 : 60;
    $(key).step = geographic ? 0.1 : 1;
  }
  $('geo-signal-timing').hidden = !geographic;
  $('geo-green-timing').hidden = !noPattern;
  $('second-timing').hidden = combinedOnly;
  $('no-pattern-help').hidden = geographic || !noPattern;
}

function updateSettings() {
  try {
    const scenario = readScenario();
    const selected = $('policy').value;
    if (selected === 'preset') delete scenario.control;
    else {
      const pattern = $('pattern').value;
      const starvationSteps = scenario.control?.starvation_steps;
      const starvationSeconds = scenario.control?.starvation_seconds;
      scenario.control = {policy: selected, pattern};
      if (starvationSteps !== undefined) scenario.control.starvation_steps = starvationSteps;
      if (starvationSeconds !== undefined) scenario.control.starvation_seconds = starvationSeconds;
      if (scenario.geographic) {
        scenario.control.all_red_seconds = $('geo-clearance').valueAsNumber;
        if (pattern === 'none') scenario.control.green_seconds = $('geo-green').valueAsNumber;
        else {
          scenario.control.first_seconds = $('first').valueAsNumber;
          if (pattern !== 'combined_only') scenario.control.second_seconds = $('second').valueAsNumber;
        }
      } else if (pattern !== 'none') {
        scenario.control.first = $('first').valueAsNumber;
        if (pattern !== 'combined_only') scenario.control.second = $('second').valueAsNumber;
      }
    }
    scenario.lane_counts = Object.fromEntries(laneKeys.map(lane => [lane, $('lanes-' + lane).valueAsNumber]));
    showPatternSettings(Boolean(scenario.geographic));
    $('scenario').value = JSON.stringify(scenario, null, 2);
  } catch (error) {
    $('error').textContent = error.message;
  }
}

async function post(path, scenarioJSON, fields = {}) {
  const response = await fetch('/api/' + path, {
    method: 'POST', headers: {'Content-Type': 'application/json'},
    body: '{"scenario":' + scenarioJSON + ',"options":' + JSON.stringify(fields) + '}'
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error);
  return result;
}

let roadNetworkDetails = {};

function syncLoadButton() {
  $('load-network').disabled = scenarioBusy || $('saved-network').disabled || !$('saved-network').value;
  $('load-congestion').disabled = $('load-network').disabled || !roadNetworkDetails[$('saved-network').value]?.congestion;
}

function setScenarioBusy(busy) {
  scenarioBusy = busy;
  for (const button of ['apply', 'new-network', 'example', 'corridor', 'demo', 'pedestrians']) $(button).disabled = busy;
  $('compare').disabled = busy || !model;
  $('add-vehicle').disabled = busy || !$('vehicle-start').options.length || !$('vehicle-destination').options.length;
  syncLoadButton();
}

async function apply(getDraft = readDraft) {
  if (scenarioBusy) return;
  setScenarioBusy(true);
  stop();
  $('error').textContent = '';
  try {
    const {scenario, raw} = await getDraft();
    const data = await post('simulate', raw);
    data.scenario = scenario;
    data.scenarioJSON = raw;
    data.starts = new Map((scenario.vehicles ?? []).map(vehicle => [vehicle.id, vehicle.start]));
    const entered = new Map();
    let visited = 0, travel = 0;
    for (const frame of data.frames) {
      for (const id of frame.spawned) entered.set(id, frame.time);
      for (const id of frame.arrived) {
        visited++;
        travel += frame.time - entered.get(id) + (data.time_step_seconds ? 0 : (scenario.time_step ?? 1));
      }
      frame.visited = visited;
      frame.queued = frame.queues.reduce((sum, queue) => sum + queue[3].length, 0);
      frame.pending = data.summary.total - entered.size;
      frame.meanTravel = visited ? travel / visited : null;
    }
    data.peakQueueStep = data.frames.reduce((peak, frame, i) =>
      frame.queued > (data.frames[peak - 1]?.queued ?? 0) ? i + 1 : peak, 0);
    model = data;
    const patterns = Object.values(data.patterns);
    const signals = data.geometry ? ' · 신호 지점 ' + patterns.filter(phases => phases.length).length + '곳' : '';
    $('grid-size').textContent = '도로 ' + data.roads.length + '개 · 교차로 ' + patterns.length + '개' + signals;
    $('scenario').value = raw;
    syncSettings(scenario, data);
    $('empty-map').hidden = true;
    canvas.hidden = false;
    $('comparison').textContent = '현재 지도와 차량으로 FIFO·Greedy·고정 순환·Max Pressure를 비교합니다.';
    showStep(0);
  } catch (error) {
    $('error').textContent = error.message;
    if (!model) $('state').textContent = '입력 확인';
  } finally {
    setScenarioBusy(false);
  }
}

function loadScenario(path, message) {
  return apply(async () => {
    const response = await fetch(path);
    if (!response.ok) {
      const result = await response.json().catch(() => null);
      throw new Error(result?.error ?? message);
    }
    const raw = await response.text(), scenario = parseScenario(raw);
    if (scenario.pedestrians === undefined && model?.scenario.pedestrians !== undefined) {
      scenario.pedestrians = model.scenario.pedestrians;
      return {scenario, raw: JSON.stringify(scenario, null, 2)};
    }
    return {scenario, raw};
  });
}

async function refreshRoadNetworks() {
  const select = $('saved-network'), previous = select.value, status = $('saved-network-status');
  select.disabled = $('refresh-networks').disabled = true;
  syncLoadButton();
  status.textContent = '목록을 불러오는 중…';
  try {
    const response = await fetch('/api/road-networks');
    if (!response.ok) throw new Error();
    const {networks, details = {}} = await response.json();
    roadNetworkDetails = details;
    select.replaceChildren(new Option('도로망 선택', ''), ...networks.map(name => new Option(details[name]?.label ?? name, name)));
    select.value = networks.includes(previous) ? previous : networks[0] ?? '';
    select.disabled = !networks.length;
    status.textContent = networks.length ? '' : '아직 저장된 도로망이 없습니다.';
  } catch {
    select.disabled = !previous;
    status.textContent = '저장된 도로망 목록을 불러오지 못했습니다.';
  } finally {
    $('refresh-networks').disabled = false;
    syncLoadButton();
  }
}

function comparisonTable(titles, values) {
  const table = document.createElement('table'), header = table.createTHead().insertRow();
  for (const title of titles) {
    const cell = document.createElement('th');
    cell.scope = 'col';
    cell.textContent = title;
    header.append(cell);
  }
  const rows = table.createTBody();
  for (const entries of values) {
    const row = rows.insertRow();
    for (const entry of entries) row.insertCell().textContent = entry;
  }
  return table;
}

async function compare() {
  const current = model;
  $('compare').disabled = true;
  $('comparison').textContent = '비교 중…';
  try {
    const results = await post('compare', current.scenarioJSON);
    if (current !== model) return;
    const number = value => value == null ? '—' : value.toFixed(2);
    const entries = Object.entries(results);
    const panel = $('comparison');
    const seconds = current.time_step_seconds;
    panel.replaceChildren(comparisonTable(['방식', '도착 차량', seconds ? '평균 지체 (초)' : '평균 지체',
      seconds ? '평균 이동 시간 (초)' : '평균 이동 시간', seconds ? '종료 시각 (초)' : '종료 단계'],
      entries.map(([policy, metrics]) => [policyLabels[policy], metrics.arrived + ' / ' + metrics.total,
        number(metrics.mean_delay), number(metrics.mean_travel_time),
        metrics.complete ? (seconds ? number(metrics.last_tick_time) : metrics.steps) :
          '미완료 (' + (seconds ? number(metrics.last_tick_time) : metrics.steps) + ')'])));
    const detailed = results.max_pressure?.evaluation;
    if (!detailed) return;

    const note = document.createElement('p');
    note.className = 'help';
    const {window_steps} = detailed;
    note.textContent = '대기열과 통과량의 공통 관측 구간은 처음 ' +
      (seconds ? clockNumber.format(window_steps * seconds) + '초' : window_steps + '단계') + '입니다.';
    panel.append(note, comparisonTable(
      ['방식', '평균 대기', '평균 대기열', '최대 방향 대기열', '교차로 통과', '대기 P95 / 최대',
        '최악 방향 평균 지체', '평균 정지'],
      entries.map(([policy, {evaluation: e}]) => [policyLabels[policy], number(e.mean_wait),
        number(e.mean_queue), e.max_approach_queue, e.throughput, number(e.wait_p95) + ' / ' + number(e.max_wait),
        number(e.worst_direction_delay), number(e.mean_stops)])));

    const details = document.createElement('details'), summary = document.createElement('summary');
    summary.textContent = '교차로·방향별 지표';
    details.append(summary, comparisonTable(['방식', '교차로·방향', '평균 지체', '평균 대기열', '최대 대기열'],
      entries.flatMap(([policy, {evaluation: e}]) => Object.entries(e.directions).map(([direction, d]) =>
        [policyLabels[policy], direction, number(d.mean_delay), number(d.mean_queue), d.max_queue]))));
    details.append(comparisonTable(['방식', '교차로', '통과 차량 수'],
      entries.flatMap(([policy, {evaluation: e}]) => Object.entries(e.throughput_by_intersection).map(([point, count]) =>
        [policyLabels[policy], point, count]))));
    panel.append(details);
  } catch (error) {
    if (current === model) $('comparison').textContent = error.message;
  } finally {
    if (current === model) $('compare').disabled = scenarioBusy;
  }
}

$('scenario-form').onsubmit = event => { event.preventDefault(); apply(); };
$('pedestrians').onchange = () => apply(() => {
  const {scenario} = readDraft();
  scenario.pedestrians = $('pedestrians').checked;
  return {scenario, raw: JSON.stringify(scenario, null, 2)};
});
$('new-network').onclick = startNewNetwork;
$('example').onclick = () => loadScenario('/api/scenario', '예제를 불러오지 못했습니다.');
$('corridor').onclick = () => loadScenario('/api/corridor', '예제를 불러오지 못했습니다.');
$('saved-network').onchange = syncLoadButton;
$('refresh-networks').onclick = refreshRoadNetworks;
function loadNetworkPreset(preset) {
  const name = $('saved-network').value;
  if (name) return loadScenario('/api/road-networks/' + encodeURIComponent(name) + '?preset=' + preset, '도로망을 불러오지 못했습니다.');
}
$('load-network').onclick = () => loadNetworkPreset('example');
$('load-congestion').onclick = () => loadNetworkPreset('congestion');
$('compare').onclick = compare;
$('demo').onclick = () => apply(async () => {
  const {scenario, raw} = readDraft();
  const result = await post('demo', raw);
  scenario.vehicles = result.vehicles;
  return {scenario, raw: JSON.stringify(scenario, null, 2)};
});
$('add-vehicle').onclick = async () => {
  if (scenarioBusy) return;
  setScenarioBusy(true);
  try {
    const {scenario, raw} = readDraft();
    const start = $('vehicle-start').value, destination = $('vehicle-destination').value;
    const spawnTime = $('vehicle-time').valueAsNumber;
    if (!Number.isFinite(spawnTime) || spawnTime < 0) throw new Error('진입 시각을 0 이상의 숫자로 입력하세요.');
    const {path} = await post('route', raw, {start, destination});
    scenario.vehicles ??= [];
    const ids = new Set(scenario.vehicles.map(vehicle => vehicle.id));
    let count = scenario.vehicles.length + 1;
    while (ids.has('V' + count)) count++;
    const id = 'V' + count;
    scenario.vehicles.push({id, start, destination, path, spawn_time: spawnTime});
    $('scenario').value = JSON.stringify(scenario, null, 2);
    $('error').textContent = '';
    $('layout-note').textContent = id + ' 차량을 추가했습니다. 시뮬레이션 적용을 누르세요.';
  } catch (error) {
    $('error').textContent = error.message;
  } finally {
    setScenarioBusy(false);
  }
};
$('roads').oninput = () => { networkEdited = true; };
$('ports').oninput = () => {
  networkEdited = true;
  try { updatePorts(Object.keys(readPorts())); }
  catch { updatePorts([]); }
};
for (const id of ['policy', 'pattern', 'first', 'second', 'geo-green', 'geo-clearance', ...laneKeys.map(lane => 'lanes-' + lane)]) {
  $(id).onchange = updateSettings;
}
$('scenario').onchange = () => {
  try {
    const scenario = readScenario();
    const previous = model?.scenario;
    const sameNetwork = previous && ['rows', 'cols', 'layout', 'roads', 'ports', 'auto_ports', 'geographic']
      .every(key => JSON.stringify(scenario[key]) === JSON.stringify(previous[key]));
    syncSettings(scenario, sameNetwork ? model : undefined);
  }
  catch (error) { $('error').textContent = error.message; }
};
$('scenario').onfocus = () => {
  if (!networkEdited) return;
  try { $('scenario').value = readDraft().raw; }
  catch (error) { $('error').textContent = error.message; }
};
$('reset').onclick = () => { stop(); showStep(0); };
$('previous').onclick = () => { stop(); showStep(index - 1); };
$('next').onclick = () => { stop(); advance(); };
$('peak-queue').onclick = () => { stop(); showStep(model.peakQueueStep); };
$('seek').oninput = event => { stop(); showStep(Number(event.target.value)); };
$('play').onclick = () => {
  if (timer !== null) { stop(); return; }
  if (index === model.frames.length) showStep(0);
  $('play').textContent = '일시 정지';
  timer = setInterval(advance, playbackInterval());
  advance();
};
$('geo-playback-rate').onchange = () => {
  if (timer === null) return;
  clearInterval(timer);
  timer = setInterval(advance, playbackInterval());
  drawMap(true);
};
new ResizeObserver(() => drawMap()).observe(canvas.parentElement);

function startNewNetwork() {
  const scenario = {roads: [], ports: {}, vehicles: [], control: {policy: 'fifo', pattern: 'none'}};
  $('scenario').value = JSON.stringify(scenario, null, 2);
  syncSettings(scenario);
  stop();
  cancelAnimationFrame(animation);
  model = null;
  index = 0;
  canvas.hidden = true;
  $('empty-map').hidden = false;
  for (const id of ['play', 'previous', 'next', 'reset', 'seek', 'compare']) $(id).disabled = true;
  $('seek').max = $('seek').value = 0;
  $('step-label').textContent = '0 / 0';
  $('clock').textContent = $('state').textContent = '시작 전';
  $('state').classList.remove('warning');
  $('grid-size').textContent = '도로망을 입력하거나 예제를 불러오세요.';
  $('comparison').textContent = '현재 지도와 차량으로 FIFO·Greedy·고정 순환을 비교합니다.';
  for (const id of ['arrived', 'queued', 'pending', 'travel']) $(id).textContent = '—';
  $('pedestrian-status').hidden = true;
  $('error').textContent = '';
  showEvents();
}

function start() {
  if (location.protocol === 'file:') {
    $('file-help').hidden = false;
    for (const id of ['apply', 'example', 'corridor', 'demo', 'new-network', 'add-vehicle',
      'refresh-networks', 'load-network', 'load-congestion', 'pedestrians']) $(id).disabled = true;
    $('grid-size').textContent = '서버 접속 필요';
    $('state').textContent = '시작 전';
    return;
  }
  startNewNetwork();
  refreshRoadNetworks();
}
bindGeographicMap();
start();
