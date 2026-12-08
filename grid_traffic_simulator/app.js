const $ = id => document.getElementById(id);
const canvas = $('map');
const ctx = canvas.getContext('2d');
const directions = [[1, 0], [0, -1], [-1, 0], [0, 1]];
const stride = 184, margin = 96, roadHalf = 27, shownPerLane = 4;
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const playbackDelay = 760, laneKeys = ['L', 'S', 'R', 'LS'];
const policyLabels = {fifo: 'FIFO', greedy: 'Greedy', round_robin: '고정 순환'};
let model = null, index = 0, timer = null, animation = 0;
let networkEdited = false;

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

function laneOffset(slot) {
  return (slot + .5) * roadHalf / model.lane_kinds.length;
}

function boardSize() {
  return {width: 2 * margin + (model.cols - 1) * stride, height: 2 * margin + (model.rows - 1) * stride};
}

function frameAt(step) {
  return model.frames[step - 1];
}

function queuePositions(frame) {
  const positions = new Map();
  for (const [point, direction, movement, cars] of frame?.queues ?? []) {
    cars.slice(0, shownPerLane).forEach((id, rank) => {
      positions.set(id, {...approach(point, direction, 46 + rank * 13, laneOffset(movement)),
        point, angle: (direction % 2) * Math.PI / 2});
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
  const laneCount = model.lane_kinds.length;
  const laneWidth = roadHalf / laneCount;
  for (const [point, arms] of Object.entries(model.arms)) {
    for (const [direction, arm] of arms.entries()) {
      if (arm === null) continue;
      const extent = armLength(arm);
      for (let lane = -(laneCount - 1); lane < laneCount; lane++) {
        const start = approach(point, direction, roadHalf, lane * laneWidth);
        const end = approach(point, direction, extent, lane * laneWidth);
        ctx.strokeStyle = lane === 0 ? '#debc73' : '#a5b0ae'; ctx.lineWidth = Math.min(.8, laneWidth / 5);
        ctx.setLineDash(lane === 0 ? [] : [6, 6]);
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
      for (const [slot, movements] of model.lane_kinds.entries()) {
        const mark = {0: '↰', 1: '↑', 2: '↱', '0,1': '↰↑'}[movements.join(',')];
        const marker = approach(point, direction, 58, laneOffset(slot));
        ctx.save(); ctx.translate(marker.x, marker.y); ctx.rotate((direction + 1) * -Math.PI / 2);
        ctx.font = '600 ' + Math.min(9, laneWidth) + 'px system-ui'; ctx.textAlign = 'center';
        ctx.fillStyle = '#c0cdca'; ctx.fillText(mark, 0, 0, laneWidth); ctx.restore();
        if (model.scenario.control && movements.includes(2)) continue;
        const light = approach(point, direction, 36, laneOffset(slot));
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
  for (const [point, direction, movement, cars] of frame?.queues ?? []) {
    if (cars.length <= shownPerLane) continue;
    const pos = approach(point, direction, 46 + shownPerLane * 13, laneOffset(movement));
    ctx.font = '700 8px system-ui'; ctx.textAlign = 'center';
    ctx.fillStyle = '#fff'; ctx.fillText('+' + (cars.length - shownPerLane), pos.x, pos.y);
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
  ctx.save(); ctx.translate(x, y); ctx.rotate(position.angle ?? 0);
  ctx.fillStyle = blocked ? '#a93253' : '#f1bc61';
  ctx.strokeStyle = '#263934'; ctx.lineWidth = 0.9;
  ctx.beginPath(); ctx.roundRect(-5.5, -half, 11, 2 * half, Math.min(half, 2)); ctx.fill(); ctx.stroke();
  ctx.restore();
  ctx.font = '700 6.8px system-ui'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillStyle = blocked ? '#fff' : '#212922';
  ctx.fillText(id.length > 2 ? id.slice(0, 2) : id, x, y + 0.2);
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
    ['우회전 양보', (frame?.yielded ?? []).map(([id, edge]) => id + ' · ' + edge), 'blocked'],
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
    empty.textContent = index ? '이번 단계에는 차량 이벤트가 없습니다.' : '재생하면 차량 이동이 표시됩니다.';
    box.append(empty);
  }
}

function showStep(step, animate = false) {
  index = step;
  const frame = frameAt(index);
  const total = model.frames.length;
  const finished = index === total;
  $('clock').textContent = frame ? '시각 ' + frame.time : '시작 전';
  $('state').textContent = finished ? (model.summary.complete ? '완료' : '단계 한도 도달') : index ? '진행 중' : '재생 준비';
  $('state').classList.toggle('warning', finished && !model.summary.complete);
  $('arrived').textContent = (frame?.visited ?? 0) + ' / ' + model.summary.total + '대';
  $('queued').textContent = (frame?.queued ?? 0) + '대';
  $('pending').textContent = (frame?.pending ?? model.summary.total) + '대';
  $('travel').textContent = frame?.meanTravel == null ? '—' : frame.meanTravel.toFixed(2);
  $('step-label').textContent = index + ' / ' + total;
  $('seek').max = total; $('seek').value = index; $('seek').disabled = !total;
  $('previous').disabled = index === 0;
  $('next').disabled = finished;
  $('reset').disabled = index === 0;
  $('play').disabled = !total;
  showEvents(frame);
  drawMap(animate);
}

function stop() {
  clearInterval(timer);
  timer = null;
  $('play').textContent = '자동 재생';
}

function advance() {
  if (index >= model.frames.length) return;
  showStep(index + 1, true);
  if (index === model.frames.length) stop();
}

function readScenario() {
  const raw = $('scenario').value;
  if (!raw.trim()) throw new Error('시나리오 JSON을 입력하세요.');
  let scenario;
  try { scenario = JSON.parse(raw); }
  catch { throw new Error('시나리오의 JSON 형식을 확인하세요.'); }
  if (!scenario || typeof scenario !== 'object' || Array.isArray(scenario)) throw new Error('시나리오는 JSON 객체여야 합니다.');
  return scenario;
}

function updatePorts(ports) {
  for (const id of ['vehicle-start', 'vehicle-destination']) {
    const select = $(id), previous = select.value;
    select.replaceChildren(...ports.map(port => {
      const option = document.createElement('option');
      option.value = option.textContent = port;
      return option;
    }));
    select.value = ports.includes(previous) ? previous : ports[id === 'vehicle-start' ? 0 : 1] ?? '';
  }
  $('add-vehicle').disabled = ports.length < 2;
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
  if (!networkEdited) return {scenario, raw: $('scenario').value};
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
  return {scenario, raw: JSON.stringify(scenario, null, 2)};
}

function syncSettings(scenario, data) {
  const roads = scenario.roads ?? data?.roads ?? [];
  const ports = scenario.ports ?? (scenario.roads === undefined ? data?.explicit_ports : undefined) ?? {};
  $('roads').value = roads.map(([a, b, limit]) => a + ' - ' + b +
    (limit === undefined ? '' : ' | ' + limit)).join('\n');
  $('ports').value = Object.entries(ports).map(([name, [row, col, side]]) =>
    name + ' ' + row + ',' + col + ' ' + side).join('\n');
  networkEdited = false;
  $('policy').value = scenario.control?.policy ?? 'preset';
  $('pattern').value = scenario.control?.pattern ?? 'straight_first';
  $('first').value = scenario.control?.first ?? 1;
  $('second').value = scenario.control?.second ?? 1;
  showPatternSettings();
  for (const lane of laneKeys) $('lanes-' + lane).value = scenario.lane_counts?.[lane] ?? (lane === 'LS' ? 0 : 1);
  $('layout-note').textContent = '';
  updatePorts(Object.keys(data?.ports ?? ports));
}

function showPatternSettings() {
  $('pattern-settings').hidden = $('policy').value === 'preset';
  const pattern = $('pattern').value;
  const noPattern = pattern === 'none', combinedOnly = pattern === 'combined_only';
  $('pattern-timing').hidden = noPattern;
  $('first-label').textContent = combinedOnly ? '동시 신호 길이' : '첫 구간';
  $('second-timing').hidden = combinedOnly;
  $('no-pattern-help').hidden = !noPattern;
}

function updateSettings() {
  try {
    const scenario = readScenario();
    const selected = $('policy').value;
    if (selected === 'preset') delete scenario.control;
    else {
      const pattern = $('pattern').value;
      scenario.control = {policy: selected, pattern};
      if (pattern !== 'none') {
        scenario.control.first = $('first').valueAsNumber;
        if (pattern !== 'combined_only') scenario.control.second = $('second').valueAsNumber;
      }
    }
    scenario.lane_counts = Object.fromEntries(laneKeys.map(lane => [lane, $('lanes-' + lane).valueAsNumber]));
    showPatternSettings();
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

async function apply() {
  stop();
  for (const button of ['apply', 'new-network', 'example', 'corridor', 'demo', 'compare']) $(button).disabled = true;
  $('error').textContent = '';
  try {
    const {scenario, raw} = readDraft();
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
        travel += frame.time - entered.get(id) + (scenario.time_step ?? 1);
      }
      frame.visited = visited;
      frame.queued = frame.queues.reduce((sum, queue) => sum + queue[3].length, 0);
      frame.pending = data.summary.total - entered.size;
      frame.meanTravel = visited ? travel / visited : null;
    }
    model = data;
    $('grid-size').textContent = '도로 ' + data.roads.length + '개 · 교차로 ' + Object.keys(data.patterns).length + '개';
    $('scenario').value = raw;
    syncSettings(scenario, data);
    $('empty-map').hidden = true;
    canvas.hidden = false;
    $('comparison').textContent = '현재 지도와 차량으로 FIFO·Greedy·고정 순환을 비교합니다.';
    showStep(0);
  } catch (error) {
    $('error').textContent = error.message;
    if (!model) $('state').textContent = '입력 확인';
  } finally {
    for (const button of ['apply', 'new-network', 'example', 'corridor', 'demo']) $(button).disabled = false;
    $('compare').disabled = !model;
  }
}

async function loadExample(path) {
  try {
    const response = await fetch('/api/' + path);
    if (!response.ok) throw new Error('예제를 불러오지 못했습니다.');
    $('scenario').value = await response.text();
    networkEdited = false;
    await apply();
  } catch (error) {
    $('error').textContent = error.message;
  }
}

async function compare() {
  const current = model;
  $('compare').disabled = true;
  $('comparison').textContent = '비교 중…';
  try {
    const results = await post('compare', current.scenarioJSON);
    if (current !== model) return;
    const table = document.createElement('table'), header = table.createTHead().insertRow();
    for (const title of ['방식', '도착 차량', '평균 지체', '평균 이동 시간', '종료 단계']) {
      const cell = document.createElement('th');
      cell.scope = 'col'; cell.textContent = title; header.append(cell);
    }
    const number = value => value == null ? '—' : value.toFixed(2);
    const rows = table.createTBody();
    for (const [policy, metrics] of Object.entries(results)) {
      const row = rows.insertRow();
      for (const value of [policyLabels[policy], metrics.arrived + ' / ' + metrics.total,
        number(metrics.mean_delay), number(metrics.mean_travel_time),
        metrics.complete ? metrics.steps : '미완료 (' + metrics.steps + ')']) row.insertCell().textContent = value;
    }
    $('comparison').replaceChildren(table);
  } catch (error) {
    if (current === model) $('comparison').textContent = error.message;
  } finally {
    if (current === model) $('compare').disabled = false;
  }
}

$('scenario-form').onsubmit = event => { event.preventDefault(); apply(); };
$('new-network').onclick = startNewNetwork;
$('example').onclick = () => loadExample('scenario');
$('corridor').onclick = () => loadExample('corridor');
$('compare').onclick = compare;
$('demo').onclick = async () => {
  $('demo').disabled = true;
  try {
    const {scenario, raw} = readDraft();
    const result = await post('demo', raw);
    scenario.vehicles = result.vehicles;
    $('scenario').value = JSON.stringify(scenario, null, 2);
    await apply();
  } catch (error) {
    $('error').textContent = error.message;
  } finally {
    $('demo').disabled = false;
  }
};
$('add-vehicle').onclick = async () => {
  $('add-vehicle').disabled = true;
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
    $('add-vehicle').disabled = $('vehicle-start').options.length < 2;
  }
};
$('roads').oninput = () => { networkEdited = true; };
$('ports').oninput = () => {
  networkEdited = true;
  try { updatePorts(Object.keys(readPorts())); }
  catch { updatePorts([]); }
};
for (const id of ['policy', 'pattern', 'first', 'second', ...laneKeys.map(lane => 'lanes-' + lane)]) {
  $(id).onchange = updateSettings;
}
$('scenario').onchange = () => {
  try {
    const scenario = readScenario();
    const previous = model?.scenario;
    const sameNetwork = previous && ['rows', 'cols', 'layout', 'roads', 'ports']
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
$('seek').oninput = event => { stop(); showStep(Number(event.target.value)); };
$('play').onclick = () => {
  if (timer !== null) { stop(); return; }
  if (index === model.frames.length) showStep(0);
  $('play').textContent = '일시 정지';
  timer = setInterval(advance, playbackDelay);
  advance();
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
  $('error').textContent = '';
  showEvents();
}

function start() {
  if (location.protocol === 'file:') {
    $('file-help').hidden = false;
    for (const id of ['apply', 'example', 'corridor', 'demo', 'new-network', 'add-vehicle']) $(id).disabled = true;
    $('grid-size').textContent = '서버 접속 필요';
    $('state').textContent = '시작 전';
    return;
  }
  startNewNetwork();
}
start();
