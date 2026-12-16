const $ = id => document.getElementById(id);
const canvas = $('map');
const ctx = canvas.getContext('2d');
const directions = [[1, 0], [0, -1], [-1, 0], [0, 1]];
const margin = 96, roadHalf = 27;
let stride = 133;
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const playbackDelay = 760, laneKeys = ['L', 'S', 'R', 'LS'];
const policyLabels = {fifo: 'FIFO', greedy: 'Greedy', round_robin: '고정 순환',
  max_pressure: 'Max Pressure', dp_approx: '근사 DP', dp_full_phases: '근사 DP · 16현시',
  dp_exact: '정확한 DP', dp_greedy: 'DP(2) + Greedy',
  dp_greedy_full_phases: 'DP(2) + Greedy · 16현시',
  bucheon_tod: '부천 시간대별 신호', webster: 'Webster 고정 시간제', mpc_greedy: 'MPC · Greedy 후보'};
const basicPolicies = ['fifo', 'greedy', 'round_robin', 'max_pressure'];
const comparisonLabels = {preset: '시나리오 지정 신호', ...policyLabels};
const isMpc = policy => policy.startsWith('mpc_');
const isPlanned = policy => ['webster', 'dp_full_phases', 'dp_greedy_full_phases'].includes(policy) || isMpc(policy);
const plannedGreenMinimum = seconds => Math.max(3, Math.ceil(22 / (seconds > 0 ? seconds : 1)));
const caseLabels = {minimal: '기능 확인', sparse: '한밤중의 적은 교통량', balanced: '고른 배경 교통',
  commute: '출근 방향 쏠림', changing_flow: '방향별 교대 피크', platoons: '차량 무리 반복 유입',
  left_turn: '좌회전 집중', pedestrians: '보행자와 하교 수요', bottleneck: '공사 병목',
  pulse_recovery: '행사 종료 직후', extreme: '극심한 정체', sample_mon_night: '부천 야간 표본',
  sample_mon_am: '부천 오전 표본', sample_mon_pm: '부천 오후 표본'};
const demandLabels = {low: '저수요', medium: '중수요', high: '고수요'};
let testCases = [], bucheonSamples = [];
const phaseLabels = ['남북 직진', '동서 직진', '남북 좌회전', '동서 좌회전'];
let roadNetworkDetails = {};
let model = null, index = 0, timer = null, animation = 0;
let playbackSpeed = 1;
let gridVehicleCount;
let renderedPositions = new Map();
const vehicleTrails = new Map();
let renderScene = null;
const camera = {x: 0, y: 0, zoom: 1, layout: null};
const viewport = {width: 0, height: 0, ratio: 1};
let drag = null, grassPattern = null;
const grassImage = new Image();
grassImage.onload = () => {
  grassPattern = ctx.createPattern(grassImage, 'repeat');
  grassPattern.setTransform(new DOMMatrix().scale(.4 / 3));
  repaintMap();
};
grassImage.src = '/assets/grass.png';
const vehicleColors = new Map(), usedVehicleColors = new Set();

function vehicleColor(id) {
  if (!vehicleColors.has(id)) {
    let color;
    do {
      const channels = crypto.getRandomValues(new Uint8Array(3));
      color = 'rgb(' + Array.from(channels, value => 128 + (value % 128)).join(',') + ')';
    } while (usedVehicleColors.has(color));
    vehicleColors.set(id, color);
    usedVehicleColors.add(color);
  }
  return vehicleColors.get(id);
}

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

function armLength(port) {
  return typeof port === 'string' ? (port.includes(':') ? stride / 2 - 4 : margin) : stride / 2;
}

function roadExtent(point, direction, port) {
  if (typeof port === 'number') return stride * port / 2;
  if (!port) return stride / 2;
  const origin = center(point), [dx, dy] = directions[direction];
  const bounds = {left: -camera.x / camera.zoom, right: (viewport.width - camera.x) / camera.zoom,
    top: -camera.y / camera.zoom, bottom: (viewport.height - camera.y) / camera.zoom};
  const distance = dx > 0 ? bounds.right - origin.x : dx < 0 ? origin.x - bounds.left
    : dy > 0 ? bounds.bottom - origin.y : origin.y - bounds.top;
  return Math.max(margin, distance + roadHalf);
}

function laneLayout(point, direction) {
  return model.approach_lanes?.[point]?.[direction] ?? model.lane_kinds;
}

function laneOffset(point, direction, slot) {
  return (slot + .5) * roadHalf / Math.max(1, laneLayout(point, direction).length);
}

function boardSize() {
  return {width: 2 * margin + (model.cols - 1) * stride, height: 2 * margin + (model.rows - 1) * stride};
}

function roadCapacity(scenario) {
  const counts = {L: 1, S: 1, R: 1, LS: 0, ...scenario.lane_counts};
  const capacities = [scenario.lane_capacity ?? [5, 5, 5], ...Object.values(scenario.edge_capacities ?? {})];
  const values = capacities.flatMap(raw => {
    const expanded = [...raw.slice(0, 3), raw[3] ?? Math.min(raw[0], raw[1])];
    return ['L', 'S', 'R', 'LS'].flatMap((kind, i) => counts[kind] > 0 ? [Number(expanded[i])] : []);
  });
  return Math.max(1, ...values.map(Math.ceil));
}

function setUniformCapacity(scenario, capacity) {
  if (!Number.isInteger(capacity) || capacity < 1) throw new Error('차로당 수용량은 1대 이상의 정수여야 합니다.');
  scenario.lane_capacity = [capacity, capacity, capacity, capacity];
  delete scenario.edge_capacities;
  delete scenario.road_length;
}

function showRoadCapacity() {
  $('road-capacity-value').textContent = $('road-capacity').valueAsNumber.toLocaleString('ko-KR') + '대';
}

function setRoadCapacity(capacity, redraw = true) {
  if (!Number.isInteger(capacity) || capacity < 1) {
    throw new Error('차로당 수용량은 1대 이상의 정수여야 합니다.');
  }
  $('road-capacity').max = Math.max(100, capacity);
  $('road-capacity').value = capacity;
  showRoadCapacity();
  // Head car, fixed 13-unit pitch, and clearance from the upstream junction.
  const nextStride = roadHalf + 8 + 46 + (capacity - 1) * 13;
  if (nextStride === stride) return;
  const col = ((viewport.width / 2 - camera.x) / camera.zoom - margin) / stride;
  const row = ((viewport.height / 2 - camera.y) / camera.zoom - margin) / stride;
  stride = nextStride;
  camera.x = viewport.width / 2 - (margin + col * stride) * camera.zoom;
  camera.y = viewport.height / 2 - (margin + row * stride) * camera.zoom;
  renderedPositions.clear(); vehicleTrails.clear(); renderScene = null;
  cancelAnimationFrame(animation);
  if (redraw) {
    if (model) drawMap(false);
    else repaintMap();
  }
}

function frameAt(step) {
  return model.frames[step - 1];
}

function queuePositions(frame) {
  const positions = new Map();
  for (const [point, direction, movement, cars] of frame?.queues ?? []) {
    cars.forEach((id, rank) => {
      const offset = laneOffset(point, direction, movement);
      positions.set(id, {...approach(point, direction, 46 + rank * 13, offset),
        point, direction, offset,
        angle: Math.atan2(-directions[direction][1], -directions[direction][0])});
    });
  }
  return positions;
}

function resizeCanvas() {
  const width = Math.max(1, canvas.clientWidth), height = Math.max(1, canvas.clientHeight);
  const ratio = Math.min(devicePixelRatio || 1, 2, 8192 / Math.max(width, height));
  if (viewport.width) {
    camera.x += (width - viewport.width) / 2;
    camera.y += (height - viewport.height) / 2;
  }
  viewport.width = width; viewport.height = height; viewport.ratio = ratio;
  const pixelsWide = Math.round(width * ratio), pixelsHigh = Math.round(height * ratio);
  if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
    canvas.width = pixelsWide; canvas.height = pixelsHigh;
  }
}

function drawTerrain() {
  const {width, height, ratio} = viewport;
  ctx.setTransform(ratio * camera.zoom, 0, 0, ratio * camera.zoom, ratio * camera.x, ratio * camera.y);
  ctx.fillStyle = grassPattern ?? '#587d35';
  ctx.fillRect(-camera.x / camera.zoom, -camera.y / camera.zoom, width / camera.zoom, height / camera.zoom);
}

function repaintMap() {
  resizeCanvas();
  if (model?.geometry) { drawMap(timer !== null); return; }
  cancelAnimationFrame(animation);
  if (renderScene) renderScene(performance.now());
  else drawTerrain();
}

function fitMap(repaint = true) {
  if (!model) return;
  resizeCanvas();
  const {width, height} = boardSize();
  const settings = document.querySelector('.settings-panel');
  const left = viewport.width > 760 && settings.open ? settings.getBoundingClientRect().right + 24 : 24;
  const bottom = document.querySelector('.playback-panel').getBoundingClientRect().height + 48;
  const availableWidth = Math.max(100, viewport.width - left - 24);
  const availableHeight = Math.max(100, viewport.height - bottom - 32);
  camera.zoom = Math.max(.03, Math.min(availableWidth / width, availableHeight / height, 3));
  camera.x = left + (availableWidth - width * camera.zoom) / 2;
  camera.y = 16 + (availableHeight - height * camera.zoom) / 2;
  if (repaint) repaintMap();
}

function drawRoads(frame) {
  for (const [point, arms] of Object.entries(model.arms)) {
    const origin = center(point);
    for (const [direction, port] of arms.entries()) {
      if (port === null && model.approach_lanes) continue;
      const extent = roadExtent(point, direction, port), end = approach(point, direction, extent, 0);
      ctx.strokeStyle = '#333333'; ctx.lineWidth = 2 * roadHalf;
      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(end.x, end.y); ctx.stroke();
    }
  }
  for (const [point, arms] of Object.entries(model.arms)) {
    for (const [direction, port] of arms.entries()) {
      if (port === null && model.approach_lanes) continue;
      const laneCount = Math.max(1, laneLayout(point, direction).length);
      const laneWidth = roadHalf / laneCount;
      const extent = roadExtent(point, direction, port);
      for (let lane = -(laneCount - 1); lane < laneCount; lane++) {
        const start = approach(point, direction, roadHalf, lane * laneWidth);
        const end = approach(point, direction, extent, lane * laneWidth);
        ctx.strokeStyle = lane === 0 ? '#debc73' : '#aeaeae'; ctx.lineWidth = Math.min(.8, laneWidth / 5);
        ctx.setLineDash(lane === 0 ? [] : [6, 6]);
        ctx.beginPath(); ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y); ctx.stroke();
      }
    }
  }
  ctx.setLineDash([]);
  for (const [point, patterns] of Object.entries(model.patterns)) {
    const {x, y} = center(point);
    ctx.fillStyle = '#333333';
    ctx.fillRect(x - roadHalf, y - roadHalf, 2 * roadHalf, 2 * roadHalf);
    ctx.font = '600 11px system-ui'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    const pattern = frame ? patterns[frame.phases[point]] : null;
    for (const [direction, port] of model.arms[point].entries()) {
      if (port === null && model.approach_lanes) continue;
      const lanes = laneLayout(point, direction), laneWidth = roadHalf / Math.max(1, lanes.length);
      const start = approach(point, direction, 30, 0);
      const end = approach(point, direction, 30, roadHalf);
      ctx.beginPath();
      ctx.strokeStyle = '#dfdfdf';
      ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y); ctx.stroke();
      for (const [slot, movements] of lanes.entries()) {
        const mark = movements.map(move => ['↰', '↑', '↱'][move]).join('');
        const marker = approach(point, direction, 58, laneOffset(point, direction, slot));
        ctx.save(); ctx.translate(marker.x, marker.y); ctx.rotate((direction + 1) * -Math.PI / 2);
        ctx.font = '600 ' + Math.min(9, laneWidth) + 'px system-ui'; ctx.textAlign = 'center';
        ctx.fillStyle = '#cacaca'; ctx.fillText(mark, 0, 0, laneWidth); ctx.restore();
        if (model.scenario.control && movements.length === 1 && movements[0] === 2) continue;
        const light = approach(point, direction, 36, laneOffset(point, direction, slot));
        const permitted = pattern && movements.some(movement => pattern[direction][movement]);
        const color = !pattern ? '#939393' : permitted ? '#0BC65B' : '#F44336';
        ctx.beginPath(); ctx.arc(light.x, light.y, Math.min(2.55, laneWidth * .35), 0, Math.PI * 2);
        ctx.fillStyle = color; ctx.fill();
      }
    }
  }
  for (const [point, slot] of frame?.pedestrian_crossings ?? []) {
    drawActiveCrosswalk(approach(point, slot, 40, -roadHalf), approach(point, slot, 40, roadHalf));
  }
}

function car(id, position) {
  const {x, y} = position;
  const half = Math.min(4, roadHalf / model.lane_kinds.length * .42);
  ctx.save(); ctx.translate(x, y); ctx.rotate(position.angle ?? 0);
  ctx.fillStyle = vehicleColor(id);
  ctx.beginPath(); ctx.roundRect(-5.5, -half, 11, 2 * half, Math.min(half, 2)); ctx.fill();
  ctx.restore();
}

function appendPath(points, point) {
  const last = points.at(-1);
  if (!last || Math.hypot(last.x - point.x, last.y - point.y) > 1e-6) points.push(point);
}

function crossingPath(source, target, point, outgoing) {
  const entry = approach(point, source.direction, roadHalf, source.offset);
  const exit = approach(point, outgoing, roadHalf, -(target.offset ?? 13.5));
  const points = [source, entry];
  if ((source.direction + 2) % 4 === outgoing) {
    // Straight traffic keeps its lane instead of bowing toward the centre.
    appendPath(points, exit);
  } else {
    // Tangents follow the approach and departure lanes inside the junction.
    const corner = source.direction % 2 ? {x: entry.x, y: exit.y} : {x: exit.x, y: entry.y};
    for (let sample = 1; sample <= 12; sample++) {
      const t = sample / 12, u = 1 - t;
      appendPath(points, {x: u * u * entry.x + 2 * u * t * corner.x + t * t * exit.x,
        y: u * u * entry.y + 2 * u * t * corner.y + t * t * exit.y});
    }
  }
  appendPath(points, target);
  return points;
}

function positionOnPath(points, time) {
  const lengths = points.slice(1).map((point, i) => Math.hypot(point.x - points[i].x, point.y - points[i].y));
  let distance = Math.max(0, Math.min(1, time)) * lengths.reduce((sum, length) => sum + length, 0);
  for (let i = 0; i < lengths.length; i++) {
    if (distance <= lengths[i] && lengths[i] > 0) {
      const from = points[i], to = points[i + 1], fraction = distance / lengths[i];
      return {x: from.x + (to.x - from.x) * fraction, y: from.y + (to.y - from.y) * fraction,
        angle: Math.atan2(to.y - from.y, to.x - from.x), remainingPath: points.slice(i + 1)};
    }
    distance -= lengths[i];
  }
  return {...points.at(-1), remainingPath: []};
}

function trailSettings() {
  return {length: 16 + playbackSpeed * 3, lifetime: 300 + playbackSpeed * 7};
}

function addTrailPoint(id, point, now) {
  let samples = vehicleTrails.get(id);
  if (!samples) { samples = []; vehicleTrails.set(id, samples); }
  const last = samples.at(-1);
  if (!last || Math.hypot(point.x - last.x, point.y - last.y) > .05) {
    samples.push({x: point.x, y: point.y, time: now});
  }
}

function traceMotion(id, record, progress, now) {
  const previous = record.tracedProgress ?? 0;
  const points = record.points;
  const lengths = points.slice(1).map((point, i) => Math.hypot(point.x - points[i].x, point.y - points[i].y));
  const total = lengths.reduce((sum, length) => sum + length, 0);
  addTrailPoint(id, positionOnPath(points, previous), record.tracedAt ?? now);
  let distance = 0;
  for (let i = 0; i < lengths.length; i++) {
    distance += lengths[i];
    const fraction = total ? distance / total : 1;
    if (fraction > previous && fraction < progress) {
      const timestamp = (record.tracedAt ?? now) + (now - (record.tracedAt ?? now)) * (fraction - previous) / (progress - previous);
      addTrailPoint(id, points[i + 1], timestamp);
    }
  }
  addTrailPoint(id, positionOnPath(points, progress), now);
  record.tracedProgress = progress; record.tracedAt = now;
}

function drawTrails(now) {
  const {length, lifetime} = trailSettings();
  let visible = false;
  ctx.save(); ctx.lineWidth = 4; ctx.lineCap = 'round'; ctx.lineJoin = 'round'; ctx.setLineDash([]);
  for (const [id, samples] of vehicleTrails) {
    if (!samples.length || now - samples.at(-1).time >= lifetime) { vehicleTrails.delete(id); continue; }
    while (samples.length > 1 && samples[1].time < now - lifetime) samples.shift();
    let travelled = 0;
    for (let i = samples.length - 1; i > 0; i--) {
      const segment = Math.hypot(samples[i].x - samples[i - 1].x, samples[i].y - samples[i - 1].y);
      if (travelled + segment > length) {
        const fraction = (length - travelled) / segment, recent = samples[i], older = samples[i - 1];
        const tail = {x: recent.x + (older.x - recent.x) * fraction,
          y: recent.y + (older.y - recent.y) * fraction, time: recent.time + (older.time - recent.time) * fraction};
        samples.splice(0, i, tail); break;
      }
      travelled += segment;
    }
    ctx.strokeStyle = vehicleColor(id);
    for (let i = 1; i < samples.length; i++) {
      const alpha = Math.max(0, 1 - (now - samples[i].time) / lifetime) * .3 * (i / samples.length);
      if (alpha <= 0) continue;
      ctx.globalAlpha = alpha;
      ctx.beginPath(); ctx.moveTo(samples[i - 1].x, samples[i - 1].y); ctx.lineTo(samples[i].x, samples[i].y); ctx.stroke();
      visible = true;
    }
  }
  ctx.restore();
  return visible;
}

function drawMap(animate = false, previousStep = index - 1) {
  if (!model) return;
  cancelAnimationFrame(animation);
  resizeCanvas();
  if (model.geometry) { drawGeographicMap(animate, viewport); return; }
  if (!animate) vehicleTrails.clear();
  const frame = frameAt(index), previous = frameAt(index - 1);
  const after = queuePositions(frame);
  const before = animate && renderedPositions.size ? new Map(renderedPositions) : queuePositions(previous);
  const motion = new Map();
  function extendMotion(id, source, target, points) {
    let record = motion.get(id);
    if (!record) {
      const from = before.get(id) ?? source;
      record = {points: [from, ...(from.remainingPath ?? [])], target};
      motion.set(id, record);
    }
    for (const point of points) appendPath(record.points, point);
    record.target = target;
  }
  if (animate && !reducedMotion.matches) {
    for (let step = Math.max(1, previousStep + 1); step <= index; step++) {
      const event = frameAt(step), sources = queuePositions(frameAt(step - 1)), targets = queuePositions(event);
      for (const [id, edge] of event?.moved ?? []) {
        let point, outgoing, target = targets.get(id);
        if (edge.endsWith(':out')) {
          [point, outgoing] = boundary(edge.slice(0, -4));
          target = {...approach(point, outgoing, roadExtent(point, outgoing, edge.slice(0, -4)) + 12, -13.5), point, offset: 13.5};
        } else {
          const [tail, head] = edge.split('->');
          point = tail;
          const [row, col] = tail.split(',').map(Number), [nextRow, nextCol] = head.split(',').map(Number);
          outgoing = directions.findIndex(([dx, dy]) => Math.sign(nextCol - col) === dx && Math.sign(nextRow - row) === dy);
        }
        let source = sources.get(id);
        if (!source && model.starts.has(id)) {
          const [origin, direction] = boundary(model.starts.get(id));
          if (origin === point) {
            const movement = (direction + 3 - outgoing) % 4;
            const lanes = laneLayout(point, direction).map((moves, slot) => ({moves, slot}))
              .filter(lane => lane.moves.includes(movement)).sort((a, b) => a.moves.length - b.moves.length);
            const offset = laneOffset(point, direction, lanes[0]?.slot ?? 0);
            source = {...approach(point, direction, armLength(model.starts.get(id)) - 10, offset), point, direction, offset};
          }
        }
        if (source && target) extendMotion(id, source, target, crossingPath(source, target, point, outgoing));
      }
    }
    for (const [id, target] of after) {
      const source = before.get(id);
      if (motion.has(id)) appendPath(motion.get(id).points, target);
      else if (source) extendMotion(id, source, target, [target]);
    }
  }
  const start = performance.now();
  const duration = Math.max(32, 510 / playbackSpeed);
  function paint(now) {
    const t = Math.min(1, Math.max(0, (now - start) / duration));
    const displayed = new Map();
    drawTerrain();
    drawRoads(frame);
    if (animate && !reducedMotion.matches) {
      for (const [id, record] of motion) traceMotion(id, record, t, now);
    }
    for (const [id, location] of after) {
      if (motion.has(id) && t < 1) continue;
      displayed.set(id, location);
    }
    if (t < 1 && motion.size) {
      for (const [id, {points, target}] of motion) {
        const location = {...target, ...positionOnPath(points, t)};
        displayed.set(id, location);
      }
    }
    const fading = drawTrails(now);
    for (const [id, location] of displayed) car(id, location);
    if ((t < 1 && motion.size) || fading) animation = requestAnimationFrame(paint);
    renderedPositions = displayed;
  }
  renderScene = paint;
  paint(start);
}

function showStep(step, animate = false) {
  const previousStep = index;
  index = step;
  const frame = frameAt(index);
  const total = model.frames.length;
  $('arrived').textContent = frame?.visited ?? 0;
  $('queued').textContent = frame?.queued ?? 0;
  $('moving').textContent = frame?.transit?.length ?? 0;
  $('pending').textContent = frame?.pending ?? model.summary.total;
  $('arrival-duration').textContent = frame?.meanArrivalDuration == null ? '—' : frame.meanArrivalDuration.toFixed(2);
  $('step-label').textContent = model.geometry ? `${frame?.time ?? 0} / ${model.summary.last_tick_time ?? 0}초`
    : index + ' / ' + total + ' steps';
  $('seek').max = total; $('seek').value = index; $('seek').disabled = !total;
  const deadlocked = model.summary.deadlocked === true;
  $('seek').classList.toggle('road-blocked', deadlocked);
  $('road-blocked').hidden = !deadlocked;
  $('play').disabled = !total;
  const spillback = frame?.spillback;
  $('spillback-status').hidden = !spillback;
  if (spillback) {
    $('spillback-status').textContent = `포켓 진입 차단 ${spillback.blocked.join(', ')} · 같은 차로 직진 대기 ${spillback.followers}대 · 옆 차로 통과 ${spillback.other_lane_passes}대`;
  }
  showPedestrianStatus(frame);
  drawMap(animate, previousStep);
}

function setPlaybackState(playing) {
  const button = $('play');
  const label = playing ? '일시 정지' : '자동 재생';
  button.dataset.playing = String(playing);
  button.setAttribute('aria-pressed', String(playing));
  button.setAttribute('aria-label', label);
  button.title = label;
}

function stop() {
  cancelAnimationFrame(timer);
  timer = null;
  setPlaybackState(false);
}

function advance() {
  if (index >= model.frames.length) return;
  showStep(index + 1, true);
  if (index === model.frames.length) stop();
}

function startPlayback() {
  if (!model?.frames.length) return;
  if (index === model.frames.length) showStep(0);
  setPlaybackState(true);
  let previousTime = performance.now(), progress = 0;
  function tick(now) {
    progress += (now - previousTime) / playbackInterval();
    previousTime = now;
    const steps = Math.floor(progress + 1e-9);
    if (steps > 0) {
      progress = Math.max(0, progress - steps);
      showStep(Math.min(index + steps, model.frames.length), true);
    }
    if (index === model.frames.length) stop();
    else timer = requestAnimationFrame(tick);
  }
  timer = requestAnimationFrame(tick);
  advance();
}

function playbackInterval() {
  return (model?.geometry ? model.time_step_seconds * 1000 : playbackDelay) / playbackSpeed;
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

function readSize(rows, cols) {
  if (![rows, cols].every(n => Number.isSafeInteger(n) && n > 0)) throw new Error('행과 열은 양의 정수여야 합니다.');
  if (rows * cols > 400) throw new Error('화면의 배치 편집기는 최대 400칸입니다. 큰 배치는 JSON으로 입력하세요.');
}

function selectedPoints(scenario) {
  return scenario.layout ?? Array.from({length: scenario.rows}, (_, row) =>
    Array.from({length: scenario.cols}, (_, col) => [row, col])).flat();
}

function usesCurrentEngine(scenario) {
  const control = scenario.control ?? {};
  return ['geographic', 'roads', 'edge_lanes'].some(key => key in scenario)
    || isPlanned(control.policy ?? '') || ['bucheon_tod', 'bucheon_adaptive'].includes(control.policy)
    || (control.policy === 'max_pressure' && !control.durations) || ['pattern', 'first', 'second'].some(key => key in control);
}

function supportsFourPhase(scenario) {
  return !scenario.geographic && !scenario.roads && !scenario.edge_lanes;
}

function updatePorts(scenario, data) {
  if (scenario.geographic) {
    const ports = Object.entries(scenario.geographic.ports ?? {});
    return fillPortSelects(ports.filter(([, port]) => port.enter !== false).map(([id]) => id),
      ports.filter(([, port]) => port.exit !== false).map(([id]) => id));
  }
  if (data?.ports && usesCurrentEngine(scenario)) return fillPortSelects(Object.keys(data.ports));
  if (scenario.roads) return fillPortSelects(Object.keys(scenario.ports ?? {}));
  const points = selectedPoints(scenario);
  const selected = new Set(points.map(point => point.join(',')));
  const ports = [];
  for (const [row, col] of points) {
    directions.forEach(([dx, dy], direction) => {
      const nr = row + dy, nc = col + dx, side = ['E', 'N', 'W', 'S'][direction];
      if (selected.has(nr + ',' + nc)) return;
      const inside = nr >= 0 && nr < scenario.rows && nc >= 0 && nc < scenario.cols;
      ports.push(inside ? row + ',' + col + ':' + side : side + (dx ? row : col));
    });
  }
  fillPortSelects(ports);
}

function fillPortSelects(entries, exits = entries) {
  for (const [id, ports] of [['vehicle-start', entries], ['vehicle-destination', exits]]) {
    const select = $(id), previous = select.value;
    select.replaceChildren(...ports.map(port => {
      const option = document.createElement('option');
      option.value = option.textContent = port;
      return option;
    }));
    select.value = ports.includes(previous) ? previous : (ports[id === 'vehicle-start' ? 0 : 1] ?? ports[0] ?? '');
  }
  $('add-vehicle').disabled = !entries.length || !exits.length;
}

function updateLayout(scenario) {
  const selected = new Set(scenario.layout.map(point => point.join(',')));
  for (const key of Object.keys(scenario.intersections ?? {})) {
    if (!selected.has(key)) delete scenario.intersections[key];
  }
  for (const edge of Object.keys(scenario.edge_capacities ?? {})) {
    if (!edge.split('->').every(point => selected.has(point))) delete scenario.edge_capacities[edge];
  }
  for (const edge of Object.keys(scenario.edge_travel_steps ?? {})) {
    if (!edge.split('->').every(point => selected.has(point))) delete scenario.edge_travel_steps[edge];
  }
  $('scenario').value = JSON.stringify(scenario, null, 2);
  updatePorts(scenario);
}

function syncSettings(scenario, data) {
  const geographic = Boolean(scenario.geographic), fixedNetwork = geographic || Boolean(scenario.roads);
  const currentEngine = usesCurrentEngine(scenario);
  $('pedestrians').checked = scenario.pedestrians === true;
  $('grid-dimensions').hidden = fixedNetwork;
  $('grid-capacity').hidden = fixedNetwork;
  $('grid-lanes').hidden = geographic;
  $('vehicle-count').disabled = !supportsFourPhase(scenario);
  $('grid-demand-help').hidden = $('vehicle-count').disabled;
  $('demo').textContent = $('vehicle-count').disabled ? '예제 차량 생성' : '배치에 맞는 혼잡 차량 생성';
  $('step-seconds').value = scenario.time_step ?? 1;
  $('travel-steps-label').hidden = $('travel-steps').hidden = geographic;
  $('travel-steps').value = scenario.travel_steps ?? 0;
  if (!fixedNetwork) {
    setRoadCapacity(roadCapacity(scenario), false);
    $('grid-rows').value = scenario.rows;
    $('grid-cols').value = scenario.cols;
  }
  $('vehicle-count').value = scenario.vehicle_count ?? Math.max(1, Math.min(10000, scenario.vehicles?.length ?? 0));
  if (!$('vehicle-count').disabled) gridVehicleCount = $('vehicle-count').valueAsNumber;
  showVehicleCount();
  const policy = scenario.control?.policy ?? 'preset';
  $('policy').value = policy === 'dp' ? (scenario.control.dp_deadline == null ? 'dp_approx' : 'dp_exact')
    : policy === 'bucheon_adaptive' ? 'bucheon_tod' : isMpc(policy) ? 'mpc_greedy' : policy;
  const durations = scenario.control?.durations ?? [scenario.control?.first ?? 1,
    scenario.control?.first ?? 1, scenario.control?.second ?? 1, scenario.control?.second ?? 1];
  setPhaseDurations(durations);
  const control = scenario.control ?? {};
  const directionMode = !supportsFourPhase(scenario) || control.pattern
    || (!control.durations && currentEngine && !isPlanned(policy) && policy !== 'bucheon_tod');
  $('signal-mode').value = directionMode ? 'direction' : 'four_phase';
  $('bucheon-start').value = control.start_time ?? scenario.test_case?.bucheon_start_time ?? '08:00';
  $('planned-green').value = control.planned_green_steps
    ?? (policy === 'webster' ? undefined : control.green_steps)
    ?? plannedGreenMinimum(scenario.time_step);
  $('webster-green').value = policy === 'webster' ? (control.green_steps ?? 3) : 3;
  $('mpc-horizon').value = control.horizon ?? 2;
  $('webster-design').value = control.design_seconds ?? '';
  $('webster-cycle').value = control.max_cycle_seconds ?? 60;
  $('dp-deadline').value = control.dp_deadline ?? '';
  $('step-limit').value = scenario.max_steps ?? scenario.test_case?.recommended_max_steps ?? 10000;
  const pattern = control.pattern ?? (geographic ? 'none' : 'straight_first');
  $('adaptive-pattern').value = pattern;
  $('adaptive-first').value = geographic ? (pattern === 'none' ? control.green_seconds ?? 12 : control.first_seconds ?? control.first ?? 10)
    : control.first ?? 1;
  $('adaptive-second').value = geographic ? control.second_seconds ?? control.second ?? 6 : control.second ?? 1;
  $('adaptive-wait').value = geographic ? control.starvation_seconds ?? '' : control.starvation_steps ?? '';
  showPatternSettings(scenario);
  for (const lane of laneKeys) $('lanes-' + lane).value = scenario.lane_counts?.[lane] ?? (lane === 'LS' ? 0 : 1);
  updatePorts(scenario, data);
}

function showVehicleCount() {
  $('vehicle-count-value').textContent = $('vehicle-count').valueAsNumber.toLocaleString('ko-KR') + '대';
}

function showPatternSettings(scenario) {
  const selected = $('policy').value, geographic = Boolean(scenario.geographic);
  const bucheon = selected === 'bucheon_tod', planned = isPlanned(selected);
  const showMode = supportsFourPhase(scenario) && selected !== 'preset' && !bucheon && !planned;
  $('signal-mode-label').hidden = $('signal-mode').hidden = !showMode;
  const modern = !supportsFourPhase(scenario) || $('signal-mode').value === 'direction' || bucheon || planned;
  const pattern = $('adaptive-pattern').value, algorithmOnly = pattern === 'algorithm_only';
  const split = !['algorithm_only', 'none', 'combined_only'].includes(pattern);
  $('bucheon-settings').hidden = !bucheon;
  $('advanced-settings').hidden = !planned;
  $('planned-green-label').hidden = !planned || selected === 'webster';
  const minimum = plannedGreenMinimum(scenario.time_step);
  $('planned-green').min = minimum;
  $('planned-green').max = Math.max(60, minimum);
  $('planned-green').value = Math.max(minimum, $('planned-green').valueAsNumber || minimum);
  $('webster-timing').hidden = selected !== 'webster';
  $('mpc-horizon-label').hidden = !isMpc(selected);
  $('dp-deadline-label').hidden = selected !== 'dp_exact';
  $('pattern-settings').hidden = selected === 'preset' || modern;
  $('adaptive-settings').hidden = selected === 'preset' || bucheon || planned || !modern;
  $('first-phase-label').hidden = algorithmOnly || (!geographic && pattern === 'none');
  $('second-phase-label').hidden = !split;
  $('waiting-limit-label').hidden = selected !== 'max_pressure';
  $('first-phase-name').textContent = geographic ? '첫 현시(초)' : '첫 현시(step)';
  $('waiting-limit-name').textContent = geographic ? '장기 대기 기준(초)' : '장기 대기 기준(step)';
  const durations = phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber);
  const total = durations.reduce((sum, value) => sum + value, 0);
  $('duration').value = total;
  $('duration-value').textContent = total + ' step';
  durations.forEach((value, phase) => {
    $('phase-' + phase).max = 100 - total + value;
    $('phase-value-' + phase).textContent = value + ' step';
  });
  $('duration-description').textContent = durations.join(' + ') + ' = ' + total + ' step';
}

function setPhaseDurations(durations) {
  durations.forEach((value, phase) => {
    $('phase-' + phase).max = 97;
    $('phase-' + phase).value = value;
  });
}

function distributeDuration(total, weights) {
  const sum = weights.reduce((sum, value) => sum + value, 0);
  const quotas = weights.map(value => (total - 4) * value / sum);
  const durations = quotas.map(value => 1 + Math.floor(value));
  const order = quotas.map((value, phase) => ({phase, remainder: value % 1}))
    .sort((a, b) => b.remainder - a.remainder);
  const extra = total - durations.reduce((sum, value) => sum + value, 0);
  for (let i = 0; i < extra; i++) durations[order[i].phase]++;
  return durations;
}

function updateSettings() {
  try {
    const scenario = readScenario();
    const selected = $('policy').value;
    if (selected === 'preset') delete scenario.control;
    else if (selected === 'bucheon_tod') {
      scenario.control = {...scenario.control, policy: selected, start_time: $('bucheon-start').value || '08:00'};
    } else if (isPlanned(selected)) {
      const control = {...scenario.control, policy: selected};
      if (selected === 'webster') control.green_steps = $('webster-green').valueAsNumber || 3;
      else control.planned_green_steps = Math.max(plannedGreenMinimum(scenario.time_step),
        $('planned-green').valueAsNumber || 0);
      if (isMpc(selected)) control.horizon = $('mpc-horizon').valueAsNumber;
      if (selected === 'webster') {
        control.max_cycle_seconds = $('webster-cycle').valueAsNumber;
        if ($('webster-design').value) control.design_seconds = $('webster-design').valueAsNumber;
        else delete control.design_seconds;
      }
      scenario.control = control;
    } else if (!supportsFourPhase(scenario) || $('signal-mode').value === 'direction') {
      const pattern = $('adaptive-pattern').value;
      const control = {...scenario.control, policy: selected, pattern};
      delete control.durations;
      delete control.all_red_seconds;
      delete control.starvation_seconds;
      delete control.starvation_steps;
      if (scenario.geographic) {
        control[pattern === 'none' ? 'green_seconds' : 'first_seconds'] = $('adaptive-first').valueAsNumber;
        control.second_seconds = $('adaptive-second').valueAsNumber;
        if (selected === 'max_pressure' && $('adaptive-wait').value) control.starvation_seconds = $('adaptive-wait').valueAsNumber;
      } else {
        control.first = $('adaptive-first').valueAsNumber;
        control.second = $('adaptive-second').valueAsNumber;
        if (selected === 'max_pressure' && $('adaptive-wait').value) control.starvation_steps = $('adaptive-wait').valueAsNumber;
      }
      scenario.control = control;
    }
    else {
      scenario.control = {policy: selected, durations: phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber)};
    }
    if (selected === 'dp_exact') {
      if ($('dp-deadline').value) scenario.control.dp_deadline = $('dp-deadline').valueAsNumber;
      else delete scenario.control.dp_deadline;
    }
    if (!scenario.geographic) {
      scenario.lane_counts = Object.fromEntries(laneKeys.map(lane => [lane, $('lanes-' + lane).valueAsNumber]));
    }
    showPatternSettings(scenario);
    $('scenario').value = JSON.stringify(scenario, null, 2);
  } catch (error) {
    $('error').textContent = error.message;
  }
}

let operationBusy = false;
let operationStages = ['work'], operationStage = 0;
const yieldToBrowser = () => new Promise(resolve => setTimeout(resolve, 16));

function reportProgress(value, message, stage = null) {
  if (!operationBusy) return;
  if (stage && operationStages.includes(stage)) operationStage = operationStages.indexOf(stage);
  $('progress-message').textContent = message;
  if (value == null) {
    $('operation-progress').removeAttribute('value');
    $('progress-percent').textContent = '처리 중';
  } else {
    const fraction = (operationStage + Math.max(0, Math.min(1, value))) / operationStages.length;
    const percent = Math.round(fraction * 100);
    $('operation-progress').value = percent;
    $('progress-percent').textContent = percent + '%';
  }
}

async function withProgress(title, action, stages = ['work']) {
  if (operationBusy) return action();
  operationBusy = true;
  operationStages = stages; operationStage = 0;
  const main = document.querySelector('main'), previousFocus = document.activeElement;
  $('progress-title').textContent = title;
  $('progress-overlay').hidden = false;
  main.inert = true;
  main.setAttribute('aria-busy', 'true');
  $('progress-overlay').focus({preventScroll: true});
  reportProgress(null, '준비하고 있습니다.');
  try {
    await yieldToBrowser();
    return await action();
  } finally {
    $('progress-overlay').hidden = true;
    main.inert = false;
    main.removeAttribute('aria-busy');
    operationBusy = false;
    if (previousFocus?.isConnected && !previousFocus.disabled) previousFocus.focus({preventScroll: true});
  }
}

async function post(path, scenarioJSON, fields = {}, stepLimit = $("step-limit").valueAsNumber) {
  reportProgress(null, '서버에 요청을 전달하고 있습니다.', path);
  const limit = ['simulate', 'compare'].includes(path) ? stepLimit : 10000;
  if (!Number.isInteger(limit) || limit < 1 || limit > 10000) throw new Error('실행 한도를 1~10000 step으로 입력하세요.');
  const response = await fetch('/api/' + path, {
    method: 'POST', headers: {'Content-Type': 'application/json', 'Accept': 'application/x-ndjson'},
    body: '{"scenario":' + scenarioJSON + ',"max_steps":' + limit + ',"options":' + JSON.stringify(fields) + '}'
  });
  if (!response.headers.get('Content-Type')?.includes('application/x-ndjson')) {
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    return result;
  }
  const reader = response.body.getReader(), decoder = new TextDecoder();
  let buffer = '', result, received = false;
  function receive(line) {
    if (!line.trim()) return;
    const event = JSON.parse(line);
    if (event.type === 'progress') reportProgress(event.value, event.message);
    else if (event.type === 'error') throw new Error(event.error);
    else if (event.type === 'result') { result = event.data; received = true; }
  }
  try {
    while (true) {
      const {value, done} = await reader.read();
      buffer += done ? decoder.decode() : decoder.decode(value, {stream: true});
      let boundary;
      while ((boundary = buffer.indexOf('\n')) !== -1) {
        receive(buffer.slice(0, boundary));
        buffer = buffer.slice(boundary + 1);
      }
      if (done) break;
    }
    receive(buffer);
  } finally {
    reader.releaseLock();
  }
  if (!received) throw new Error('처리 결과를 받기 전에 서버 연결이 종료되었습니다.');
  reportProgress(1, '결과를 받았습니다.');
  return result;
}

async function apply() {
  return withProgress('시뮬레이션 적용', applyScenario, ['simulate', 'prepare']);
}

async function applyScenario(replay = null) {
  stop();
  for (const button of ['apply', 'example', 'corridor', 'demo', 'compare']) $(button).disabled = true;
  $('error').textContent = '';
  try {
    const scenario = replay ? JSON.parse(replay.source) : readScenario();
    const raw = replay?.source ?? $('scenario').value;
    const data = await post('simulate', raw, replay ? {policy: replay.policy} : {}, replay?.limit);
    data.scenario = scenario;
    data.scenarioJSON = raw;
    data.starts = new Map(scenario.vehicles.map(vehicle => [vehicle.id, vehicle.start]));
    const entered = new Map();
    let visited = 0, totalArrivalDuration = 0, peakQueue = 0;
    const arrivalOffset = data.geometry ? 0 : (scenario.time_step ?? 1);
    reportProgress(0, '재생 데이터를 준비하고 있습니다.', 'prepare');
    let lastYield = performance.now();
    for (let frameIndex = 0; frameIndex < data.frames.length; frameIndex++) {
      const frame = data.frames[frameIndex];
      for (const id of frame.spawned) entered.set(id, frame.time);
      for (const id of frame.arrived) {
        visited++;
        totalArrivalDuration += frame.time - entered.get(id) + arrivalOffset;
      }
      frame.visited = visited;
      frame.queued = frame.queues.reduce((sum, queue) => sum + queue[3].length, 0);
      if (frame.queued > (data.frames[peakQueue - 1]?.queued ?? 0)) peakQueue = frameIndex + 1;
      frame.pending = data.summary.total - entered.size;
      frame.meanArrivalDuration = visited ? totalArrivalDuration / visited : null;
      if (performance.now() - lastYield > 12) {
        reportProgress((frameIndex + 1) / data.frames.length, `재생 데이터 준비 ${frameIndex + 1} / ${data.frames.length} steps`);
        await yieldToBrowser();
        lastYield = performance.now();
      }
    }
    if (data.geometry && model?.geometry && JSON.stringify(scenario.geographic) === JSON.stringify(model.scenario.geographic)) {
      data.geoCamera = model.geoCamera;
    }
    model = data;
    data.peakQueue = peakQueue;
    renderScene = null;
    renderedPositions.clear();
    if (!replay) {
      const requestedLimit = $('step-limit').value;
      syncSettings(scenario, data);
      $('step-limit').value = requestedLimit;
    }
    const activeCase = scenario.test_case;
    $('test-active').hidden = !activeCase;
    if (activeCase) $('test-active').textContent = `적용한 입력 · ${caseTitle(activeCase.scenario_id ?? activeCase.id)} · ${scenario.vehicles.length}대`;
    if (!data.geometry) {
      const layout = data.rows + ':' + data.cols + ':' + Object.keys(data.patterns).join(';');
      if (camera.layout !== layout) {
        camera.layout = layout;
        fitMap(false);
      }
    }
    $('geographic-tools').hidden = !data.geometry;
    $('geo-estimated-lanes').hidden = !Object.values(scenario.geographic?.lane_sources ?? {}).includes('estimated');
    $('peak-queue').hidden = !data.geometry || !peakQueue;
    const watched = data.summary.spillback;
    $('peak-spillback').hidden = !watched?.peak_step;
    $('peak-spillback').textContent = watched?.single_lane_step ? '한 차로만 막힌 장면' : '포켓 차단 시점';
    $('replay-policy').hidden = !watched && !replay;
    if (watched || replay) {
      const label = comparisonLabels[replay?.policy ?? scenario.control?.policy ?? 'preset'];
      $('replay-policy').textContent = `재생 중 · ${label} · ${data.summary.total}대`;
    }
    $('moving-row').hidden = !data.geometry;
    $('queued-label').textContent = data.geometry ? '대기 차량' : '이동중 차량';
    if (!replay) {
      $('comparison').textContent = '현재 도로망과 차량으로 신호 정책별 성능을 비교합니다.';
    }
    showStep(replay ? watched?.single_lane_step ?? watched?.peak_step ?? 0 : 0);
    reportProgress(1, '맵과 재생 데이터 적용 완료');
    return true;
  } catch (error) {
    $('error').textContent = error.message;
  } finally {
    for (const button of ['apply', 'example', 'corridor', 'demo']) $(button).disabled = false;
    $('compare').disabled = !model;
  }
}

function loadSavedScenario(path) {
  return withProgress('도로망 불러오기', async () => {
    try {
      const response = await fetch('/api/' + path);
      if (!response.ok) {
        const result = await response.json().catch(() => null);
        throw new Error(result?.error ?? '도로망을 불러오지 못했습니다.');
      }
      const raw = await response.text(), scenario = JSON.parse(raw);
      if (!scenario.spillback_watch && scenario.pedestrians === undefined && model?.scenario.pedestrians !== undefined) {
        scenario.pedestrians = model.scenario.pedestrians;
      }
      $('step-limit').value = scenario.max_steps ?? scenario.test_case?.recommended_max_steps ?? 10000;
      $('scenario').value = JSON.stringify(scenario, null, 2);
      if (await applyScenario() && scenario.spillback_watch) {
        comparisonSelection(Object.keys(comparisonLabels));
        document.querySelector('.comparison-panel').open = true;
        await compareAlgorithms();
      }
    } catch (error) {
      $('error').textContent = error.message;
    }
  }, ['simulate', 'prepare', 'compare']);
}

function syncNetworkButtons() {
  const select = $('saved-network');
  $('load-network').disabled = select.disabled || !select.value;
  $('load-congestion').disabled = $('load-network').disabled || !roadNetworkDetails[select.value]?.congestion;
}

function loadNetworkPreset(preset) {
  const name = $('saved-network').value;
  if (name) return loadSavedScenario('road-networks/' + encodeURIComponent(name) + '?preset=' + preset);
}

async function refreshNetworks() {
  const select = $('saved-network'), previous = select.value;
  select.disabled = $('refresh-networks').disabled = true;
  syncNetworkButtons();
  try {
    const response = await fetch('/api/road-networks');
    if (!response.ok) throw new Error('저장된 도로망 목록을 불러오지 못했습니다.');
    const {networks, details = {}} = await response.json();
    roadNetworkDetails = details;
    select.replaceChildren(...networks.map(name => {
      const option = document.createElement('option');
      option.value = name;
      option.textContent = details[name]?.label ?? name;
      return option;
    }));
    select.value = networks.includes(previous) ? previous : networks[0] ?? '';
    select.disabled = !networks.length;
  } catch (error) {
    select.disabled = !previous;
    $('error').textContent = error.message;
  } finally {
    $('refresh-networks').disabled = false;
    syncNetworkButtons();
  }
}

function caseTitle(id) {
  const name = id.split('__').at(-1);
  return caseLabels[name] ?? name;
}

function selectedTestCase() {
  return testCases.find(entry => entry.id === $('test-demand').value);
}

function showTestDetails(entry, button, details) {
  $(button).disabled = !entry;
  $(details).textContent = entry
    ? `${entry.vehicles}대 · 마지막 유입 ${entry.last_spawn_s}초 · 실행 한도 ${entry.recommended_max_steps} step. ${entry.situation}`
    : '선택할 입력이 없습니다.';
}

function setTestOptions(select, choices, preferred) {
  select.replaceChildren(...choices.map(([value, label]) => {
    const option = document.createElement('option');
    option.value = value;
    option.textContent = label;
    return option;
  }));
  select.value = choices.some(([value]) => value === preferred) ? preferred : choices[0]?.[0] ?? '';
  select.disabled = !choices.length;
}

function filterTestCases() {
  const ids = new Set(testCases.filter(entry => entry.scenario_id.startsWith($('test-network').value + '__'))
    .map(entry => entry.scenario_id));
  const select = $('test-case');
  setTestOptions(select, [...ids].map(id => [id, caseTitle(id)]), select.value);
  updateTestDemand();
}

function updateTestDemand() {
  const scenarioId = $('test-case').value;
  const choices = testCases.filter(entry => entry.scenario_id === scenarioId);
  setTestOptions($('test-demand'), choices.map(entry =>
    [entry.id, `${demandLabels[entry.demand_level]} · ${entry.vehicles}대`]), scenarioId);
  showTestDetails(selectedTestCase(), 'test-load', 'test-detail');
}

function selectedBucheonSample() {
  return bucheonSamples.find(entry => entry.id === $('bucheon-sample').value);
}

async function refreshTestCases() {
  try {
    const response = await fetch('/api/test-inputs');
    if (!response.ok) throw new Error('테스트 입력 목록을 불러오지 못했습니다.');
    testCases = await response.json();
    filterTestCases();
    return testCases.length > 0;
  } catch (error) {
    $('test-detail').textContent = error.message;
    return false;
  }
}

async function refreshBucheonSamples() {
  try {
    const response = await fetch('/api/bucheon-samples');
    if (!response.ok) throw new Error('부천시 표본 목록을 불러오지 못했습니다.');
    bucheonSamples = await response.json();
    setTestOptions($('bucheon-sample'), bucheonSamples.map(entry =>
      [entry.id, `${caseTitle(entry.id)} · ${entry.bucheon_start_time}`]), $('bucheon-sample').value);
    showTestDetails(selectedBucheonSample(), 'bucheon-sample-load', 'bucheon-sample-detail');
  } catch (error) {
    $('bucheon-sample-detail').textContent = error.message;
  }
}

async function loadTestCase(entry, endpoint) {
  if (!entry) return;
  return withProgress('테스트 입력 불러오기', async () => {
    try {
      const response = await fetch(endpoint + '/' + encodeURIComponent(entry.id));
      if (!response.ok) throw new Error('테스트 입력을 불러오지 못했습니다.');
      const scenario = await response.json();
      const selected = $('policy').value;
      if (Object.hasOwn(policyLabels, selected)) {
        scenario.control.policy = selected;
        if (selected === 'bucheon_tod') scenario.control.start_time = entry.bucheon_start_time ?? $('bucheon-start').value;
        if (isPlanned(selected)) {
          if (selected === 'webster') scenario.control.green_steps = $('webster-green').valueAsNumber || 3;
          else scenario.control.planned_green_steps = Math.max(plannedGreenMinimum(scenario.time_step),
            $('planned-green').valueAsNumber || 0);
          if (isMpc(selected)) scenario.control.horizon = $('mpc-horizon').valueAsNumber;
          if (selected === 'webster') {
            scenario.control.max_cycle_seconds = $('webster-cycle').valueAsNumber;
            if ($('webster-design').value) scenario.control.design_seconds = $('webster-design').valueAsNumber;
          }
        } else if (selected !== 'bucheon_tod' && $('signal-mode').value === 'four_phase') {
          scenario.control = {policy: selected, durations: phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber)};
        }
        if (selected === 'dp_exact' && $('dp-deadline').value) scenario.control.dp_deadline = $('dp-deadline').valueAsNumber;
      }
      $('step-limit').value = entry.recommended_max_steps;
      $('scenario').value = JSON.stringify(scenario, null, 2);
      await applyScenario();
    } catch (error) {
      $('error').textContent = error.message;
    }
  }, ['simulate', 'prepare']);
}

function comparisonSelection(selected) {
  for (const policy of Object.keys(comparisonLabels)) $('compare-policy-' + policy).checked = selected.includes(policy);
}

function setupComparison() {
  $('comparison-policies').replaceChildren(...Object.entries(comparisonLabels).map(([policy, name]) => {
    const label = document.createElement('label'), input = document.createElement('input');
    input.type = 'checkbox';
    input.id = 'compare-policy-' + policy;
    label.append(input, ' ' + name);
    return label;
  }));
  comparisonSelection(basicPolicies);
}

async function loadExample(path) {
  return withProgress('예제 맵과 랜덤 차량 불러오기', () => loadExampleScenario(path), ['demo', 'simulate', 'prepare']);
}

async function loadExampleScenario(path) {
  try {
    const response = await fetch('/api/' + path);
    if (!response.ok) throw new Error('예제를 불러오지 못했습니다.');
    const raw = await response.text();
    const scenario = JSON.parse(raw);
    if (scenario.pedestrians === undefined && model?.scenario.pedestrians !== undefined) {
      scenario.pedestrians = model.scenario.pedestrians;
    }
    scenario.vehicle_count = $('vehicle-count').disabled ? gridVehicleCount ?? 360 : $('vehicle-count').valueAsNumber;
    setUniformCapacity(scenario, $('road-capacity').valueAsNumber);
    const {vehicles} = await post('demo', JSON.stringify(scenario));
    scenario.vehicles = vehicles;
    $('step-limit').value = 10000;
    $('scenario').value = JSON.stringify(scenario, null, 2);
    await apply();
  } catch (error) {
    $('error').textContent = error.message;
  }
}

async function compare() {
  return withProgress('알고리즘 비교', compareAlgorithms, ['compare']);
}

function comparisonTable(titles, rows) {
  const table = document.createElement('table'), header = table.createTHead().insertRow();
  for (const title of titles) {
    const cell = document.createElement('th');
    cell.scope = 'col'; cell.textContent = title; header.append(cell);
  }
  const body = table.createTBody();
  for (const values of rows) {
    const row = body.insertRow();
    for (const value of values) row.insertCell().append(value);
  }
  return table;
}

async function compareAlgorithms() {
  const current = model;
  $('compare').disabled = true;
  $('comparison').textContent = '비교 중…';
  try {
    const policies = Object.keys(comparisonLabels).filter(policy => $('compare-policy-' + policy).checked);
    if (!policies.length) throw new Error('비교할 신호 정책을 하나 이상 선택하세요.');
    const limit = $('step-limit').valueAsNumber;
    const results = await post('compare', current.scenarioJSON, {policies}, limit);
    if (current !== model) return;
    const geo = Boolean(current.geometry), entries = Object.entries(results);
    const number = value => value == null ? '—' : value.toFixed(2);
    const complexity = {
      fifo: 'O(NL²)', greedy: 'O(NDL²)', round_robin: 'O(NL)',
      max_pressure: current.geometry || usesCurrentEngine(current.scenario) ? 'O(NDL²)' : 'O(NL²)',
      dp_approx: 'O(HWAB)', dp_full_phases: 'O(HWAB)', dp_exact: 'O(SPᵐB)', dp_greedy: 'O(HWP²B)',
      dp_greedy_full_phases: 'O(HWP²B)', mpc_greedy: 'O(WmPB)'
    };
    const summary = entries.map(([policy, metrics]) => {
      if (metrics.planning_error) {
        return [comparisonLabels[policy], '—', '—', '—', metrics.planning_error, metrics.scheduled_all_red_steps ?? '—',
          '—', complexity[policy] ?? '—'];
      }
      const ending = geo ? number(metrics.last_tick_time) : metrics.steps;
      return [comparisonLabels[policy], metrics.arrived + ' / ' + metrics.total,
        number(metrics.mean_delay), number(metrics.mean_travel_time),
        metrics.complete ? ending : '미완료 (' + ending + ')', metrics.scheduled_all_red_steps ?? '—',
        number(metrics.signal_ms), complexity[policy] ?? '—'];
    });
    const panel = $('comparison');
    panel.replaceChildren(comparisonTable(['방식', '도착 차량', geo ? '평균 지체(초)' : '평균 지체',
      geo ? '평균 이동 시간(초)' : '평균 도착 소요 시간', geo ? '종료 시각(초)' : '종료 step',
      '공통 전적색(실행 한도)', '신호 결정(ms)', '시간복잡도'], summary));
    if (current.summary.spillback) {
      const rows = entries.filter(([, metrics]) => metrics.spillback).map(([policy, metrics]) => {
        const button = document.createElement('button');
        button.type = 'button';
        button.textContent = '지도에서 보기';
        button.setAttribute('aria-label', comparisonLabels[policy] + ' 지도에서 보기');
        button.onclick = () => withProgress('비교 결과 재생', () =>
          applyScenario({policy, limit, source: current.scenarioJSON}), ['simulate', 'prepare']);
        const {spillback, evaluation} = metrics;
        return [comparisonLabels[policy], number(evaluation.mean_wait), number(metrics.last_tick_time),
          number(spillback.blocked_seconds), spillback.peak_followers, button];
      });
      panel.prepend(comparisonTable(['방식', '평균 대기(초)', '종료 시각(초)', '포켓 차단(초)',
        '직진 대기 최대(대)', '재생'], rows));
    }
    const info = document.createElement('details');
    const label = document.createElement('summary');
    label.textContent = '계산 비용 기준';
    const note = document.createElement('p');
    note.className = 'help';
    note.textContent = '신호 결정은 전체 실행 중 신호 선택과 DP 예측에 쓴 누적 시간입니다. 복잡도는 계획 1회 기준이며 정확한 DP는 전체 계획 기준입니다. N은 교차로 수, L은 교차로당 최대 차로 수, D는 현시 또는 패턴 길이입니다. H는 예측 깊이, W는 유지 상태 수, A는 제한된 후보 수, S는 방문 상태 수, P는 최대 신호 후보 수, m은 동시 결정 지점 수입니다. B는 후보 생성·상태 복사·이동 예측·정렬을 포함한 후보당 비용 상한입니다. DP(2)는 대기 대수가 많은 두 곳을 선택합니다.';
    info.append(label, note);
    panel.append(info);
    const evaluated = entries.filter(([, metrics]) => metrics.evaluation);
    if (!evaluated.length) return;
    panel.append(comparisonTable(['방식', '평균 대기', '평균 대기열', '최대 방향 대기열', '교차로 통과',
      '대기 P95 / 최대', '최악 방향 평균 지체', '평균 정지'],
    evaluated.map(([policy, {evaluation: e}]) => [comparisonLabels[policy], number(e.mean_wait), number(e.mean_queue),
      e.max_approach_queue, e.throughput, number(e.wait_p95) + ' / ' + number(e.max_wait),
      number(e.worst_direction_delay), number(e.mean_stops)])));
    const details = document.createElement('details'), heading = document.createElement('summary');
    heading.textContent = '교차로·방향별 지표';
    details.append(heading, comparisonTable(['방식', '교차로·방향', '평균 지체', '평균 대기열', '최대 대기열'],
      evaluated.flatMap(([policy, {evaluation: e}]) => Object.entries(e.directions).map(([direction, d]) =>
        [comparisonLabels[policy], direction, number(d.mean_delay), number(d.mean_queue), d.max_queue]))));
    details.append(comparisonTable(['방식', '교차로', '통과 차량 수'],
      evaluated.flatMap(([policy, {evaluation: e}]) => Object.entries(e.throughput_by_intersection).map(([junction, count]) =>
        [comparisonLabels[policy], junction, count]))));
    panel.append(details);
  } catch (error) {
    if (current === model) $('comparison').textContent = error.message;
  } finally {
    if (current === model) $('compare').disabled = false;
  }
}

$('scenario-form').onsubmit = event => { event.preventDefault(); apply(); };
$('pedestrians').onchange = () => {
  try {
    const scenario = readScenario();
    scenario.pedestrians = $('pedestrians').checked;
    $('scenario').value = JSON.stringify(scenario, null, 2);
    return apply();
  } catch (error) {
    $('error').textContent = error.message;
  }
};
$('example').onclick = () => loadExample('scenario');
$('corridor').onclick = () => loadExample('corridor');
$('max-pressure-example').onclick = () => loadSavedScenario('max-pressure-example');
$('left-turn-pocket-example').onclick = () => loadSavedScenario('road-networks/left_turn_pocket_busy_example.json');
$('test-network').onchange = filterTestCases;
$('test-case').onchange = updateTestDemand;
$('test-demand').onchange = () => showTestDetails(selectedTestCase(), 'test-load', 'test-detail');
$('test-load').onclick = () => loadTestCase(selectedTestCase(), '/api/test-inputs');
$('bucheon-sample').onchange = () => showTestDetails(selectedBucheonSample(), 'bucheon-sample-load', 'bucheon-sample-detail');
$('bucheon-sample-load').onclick = () => loadTestCase(selectedBucheonSample(), '/api/bucheon-samples');
$('compare-quick').onclick = () => comparisonSelection(basicPolicies);
$('compare-all').onclick = () => comparisonSelection(Object.keys(comparisonLabels));
for (const [id, key] of [['step-seconds', 'time_step'], ['travel-steps', 'travel_steps']]) {
  $(id).onchange = () => {
    try {
      const scenario = readScenario();
      if (!$(id).validity.valid || !$(id).value) throw new Error('시간 설정의 입력 범위를 확인하세요.');
      scenario[key] = $(id).valueAsNumber;
      $('scenario').value = JSON.stringify(scenario, null, 2);
    } catch (error) {
      $('error').textContent = error.message;
    }
  };
}
$('refresh-networks').onclick = refreshNetworks;
$('saved-network').onchange = syncNetworkButtons;
$('load-network').onclick = () => loadNetworkPreset('example');
$('load-congestion').onclick = () => loadNetworkPreset('congestion');
$('peak-queue').onclick = () => { stop(); showStep(model.peakQueue); };
$('peak-spillback').onclick = () => {
  stop();
  const spillback = model.summary.spillback;
  showStep(spillback.single_lane_step ?? spillback.peak_step);
};
$('compare').onclick = compare;
$('demo').onclick = async () => {
  $('demo').disabled = true;
  try {
    const scenario = readScenario();
    if (!usesCurrentEngine(scenario)) scenario.vehicle_count = $('vehicle-count').valueAsNumber;
    const result = await post('demo', JSON.stringify(scenario));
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
    const scenario = readScenario();
    if (scenario.vehicles.length >= 10000) throw new Error('차량은 최대 10,000대까지 추가할 수 있습니다.');
    const start = $('vehicle-start').value, destination = $('vehicle-destination').value;
    const spawnTime = $('vehicle-time').valueAsNumber;
    if (!Number.isFinite(spawnTime) || spawnTime < 0) throw new Error('진입 시각을 0 이상의 숫자로 입력하세요.');
    const {path} = await post('route', $('scenario').value, {start, destination});
    const ids = new Set(scenario.vehicles.map(vehicle => vehicle.id));
    let count = scenario.vehicles.length + 1;
    while (ids.has('V' + count)) count++;
    const id = 'V' + count;
    scenario.vehicles.push({id, start, destination, path, spawn_time: spawnTime});
    scenario.vehicle_count = scenario.vehicles.length;
    $('vehicle-count').value = scenario.vehicle_count;
    showVehicleCount();
    $('scenario').value = JSON.stringify(scenario, null, 2);
    $('error').textContent = '';
  } catch (error) {
    $('error').textContent = error.message;
  } finally {
    $('add-vehicle').disabled = false;
  }
};
$('resize-grid').onclick = async () => {
  try {
    const draft = readScenario(), rows = $('grid-rows').valueAsNumber, cols = $('grid-cols').valueAsNumber;
    readSize(rows, cols);
    const points = selectedPoints(draft).filter(([row, col]) => row < rows && col < cols);
    reportProgress(0, '새 맵 크기를 구성하고 있습니다.');
    for (let row = 0; row < rows; row++) {
      for (let col = 0; col < cols; col++) if (row >= draft.rows || col >= draft.cols) points.push([row, col]);
      reportProgress(.8 * (row + 1) / rows, `맵 구성 ${row + 1} / ${rows}행`);
      if (row % 8 === 0) await yieldToBrowser();
    }
    if (!points.length) throw new Error('교차로가 한 곳 이상 남도록 크기를 설정하세요.');
    if (rows !== draft.rows || cols !== draft.cols) draft.vehicles = [];
    Object.assign(draft, {rows, cols, layout: points});
    updateLayout(draft);
    await applyScenario();
  } catch (error) {
    $('error').textContent = error.message;
  }
};
for (const [id, title] of [['resize-grid', '맵 크기 변경'], ['demo', '랜덤 차량 생성 및 적용'], ['add-vehicle', '차량 경로 추가']]) {
  const action = $(id).onclick;
  const stages = id === 'demo' ? ['demo', 'simulate', 'prepare']
    : id === 'resize-grid' ? ['resize', 'simulate', 'prepare'] : ['route'];
  $(id).onclick = () => withProgress(title, action, stages);
}
$('vehicle-count').oninput = showVehicleCount;
$('vehicle-count').onchange = () => $('demo').onclick();
$('road-capacity').oninput = showRoadCapacity;
$('road-capacity').onchange = () => withProgress('도로 수용량 적용', async () => {
  try {
    const scenario = readScenario();
    setUniformCapacity(scenario, $('road-capacity').valueAsNumber);
    $('scenario').value = JSON.stringify(scenario, null, 2);
    await applyScenario();
  } catch (error) {
    $('error').textContent = error.message;
  }
}, ['simulate', 'prepare']);
$('policy').onchange = () => {
  try {
    const scenario = readScenario();
    if (!scenario.spillback_watch) return updateSettings();
    const policy = $('policy').value;
    if (policy === 'preset') delete scenario.control;
    else scenario.control = {...scenario.control, policy};
    $('scenario').value = JSON.stringify(scenario, null, 2);
    return apply();
  } catch (error) {
    $('error').textContent = error.message;
  }
};
for (const id of ['signal-mode', 'adaptive-pattern', 'adaptive-first', 'adaptive-second', 'adaptive-wait',
  'bucheon-start', 'planned-green', 'mpc-horizon', 'webster-green', 'webster-design', 'webster-cycle', 'dp-deadline',
  ...laneKeys.map(lane => 'lanes-' + lane)]) {
  $(id).onchange = updateSettings;
}
$('duration').oninput = () => {
  const weights = phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber);
  setPhaseDurations(distributeDuration($('duration').valueAsNumber, weights));
  updateSettings();
};
phaseLabels.forEach((_, phase) => { $('phase-' + phase).oninput = updateSettings; });
$('scenario').onchange = () => {
  try { syncSettings(readScenario()); }
  catch (error) { $('error').textContent = error.message; }
};
$('seek').oninput = event => { stop(); showStep(Number(event.target.value)); };
$('play').onclick = () => {
  if (timer !== null) { stop(); return; }
  startPlayback();
};
$('playback-speed').oninput = event => {
  playbackSpeed = Number(event.target.value);
  $('playback-speed-value').textContent = playbackSpeed + '배속';
};
canvas.addEventListener('pointerdown', event => {
  if (model?.geometry || event.button !== 0 || drag) return;
  event.preventDefault();
  canvas.focus({preventScroll: true});
  drag = {id: event.pointerId, x: event.clientX, y: event.clientY};
  canvas.setPointerCapture(event.pointerId);
  canvas.classList.add('dragging');
});
canvas.addEventListener('pointermove', event => {
  if (!drag || event.pointerId !== drag.id) return;
  camera.x += event.clientX - drag.x;
  camera.y += event.clientY - drag.y;
  drag.x = event.clientX; drag.y = event.clientY;
  repaintMap();
});
function endDrag(event) {
  if (!drag || event.pointerId !== drag.id) return;
  drag = null;
  canvas.classList.remove('dragging');
  if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
}
canvas.addEventListener('pointerup', endDrag);
canvas.addEventListener('pointercancel', endDrag);
canvas.addEventListener('lostpointercapture', endDrag);
canvas.addEventListener('wheel', event => {
  event.preventDefault();
  const rect = canvas.getBoundingClientRect();
  const x = event.clientX - rect.left, y = event.clientY - rect.top;
  const delta = event.deltaY * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? viewport.height : 1);
  if (model?.geometry) { zoomGeographic(Math.exp(-delta * .0015), x, y); return; }
  const worldX = (x - camera.x) / camera.zoom, worldY = (y - camera.y) / camera.zoom;
  camera.zoom = Math.max(.03, Math.min(16, camera.zoom * Math.exp(-delta * .0015)));
  camera.x = x - worldX * camera.zoom;
  camera.y = y - worldY * camera.zoom;
  repaintMap();
}, {passive: false});
if (matchMedia('(max-width: 760px)').matches) document.querySelector('.settings-panel').open = false;
new ResizeObserver(repaintMap).observe(canvas.parentElement);

async function start() {
  bindGeographicMap();
  setupComparison();
  if (location.protocol === 'file:') {
    $('file-help').hidden = false;
    for (const id of ['apply', 'example', 'corridor', 'left-turn-pocket-example', 'demo', 'resize-grid', 'add-vehicle', 'refresh-networks',
      'saved-network', 'load-network', 'load-congestion', 'pedestrians']) $(id).disabled = true;
    return;
  }
  const [, hasCases] = await Promise.all([refreshNetworks(), refreshTestCases(), refreshBucheonSamples()]);
  if (hasCases) {
    $('policy').value = 'max_pressure';
    $('signal-mode').value = 'direction';
    await $('test-load').onclick();
  } else await loadExample('scenario');
}
start();
