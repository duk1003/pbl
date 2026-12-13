const $ = id => document.getElementById(id);
const canvas = $('map');
const ctx = canvas.getContext('2d');
const directions = [[1, 0], [0, -1], [-1, 0], [0, 1]];
const margin = 96, roadHalf = 27;
let stride = 133;
const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
const playbackDelay = 760, laneKeys = ['L', 'S', 'R', 'LS'];
const policyLabels = {fifo: 'FIFO', greedy: 'Greedy', round_robin: '고정 순환', max_pressure: 'Max-Pressure'};
const sideLabels = {E: '동', N: '북', W: '서', S: '남'};
const phaseLabels = ['남북 직진', '동서 직진', '남북 좌회전', '동서 좌회전'];
let model = null, index = 0, timer = null, animation = 0;
let playbackSpeed = 1;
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
  return port ? (port.includes(':') ? stride / 2 - 4 : margin) : stride / 2;
}

function roadExtent(point, direction, port) {
  if (!port) return stride / 2;
  const origin = center(point), [dx, dy] = directions[direction];
  const bounds = {left: -camera.x / camera.zoom, right: (viewport.width - camera.x) / camera.zoom,
    top: -camera.y / camera.zoom, bottom: (viewport.height - camera.y) / camera.zoom};
  const distance = dx > 0 ? bounds.right - origin.x : dx < 0 ? origin.x - bounds.left
    : dy > 0 ? bounds.bottom - origin.y : origin.y - bounds.top;
  return Math.max(margin, distance + roadHalf);
}

function laneOffset(slot) {
  return (slot + .5) * roadHalf / model.lane_kinds.length;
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
  for (const [point, direction, movement, cars, driving] of frame?.queues ?? []) {
    // A car still driving sits along the road by the share of its travel time left,
    // never closer to the junction than its place in the queue.
    const far = stride - 30;
    cars.forEach((id, rank) => {
      const distance = Math.max(46 + rank * 13, 46 + (far - 46) * (driving?.[rank] ?? 0));
      positions.set(id, {...approach(point, direction, distance, laneOffset(movement)),
        point, direction, offset: laneOffset(movement),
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
      const extent = roadExtent(point, direction, port), end = approach(point, direction, extent, 0);
      ctx.strokeStyle = '#333333'; ctx.lineWidth = 2 * roadHalf;
      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(end.x, end.y); ctx.stroke();
    }
  }
  const laneCount = model.lane_kinds.length;
  const laneWidth = roadHalf / laneCount;
  for (const [point, arms] of Object.entries(model.arms)) {
    for (const [direction, port] of arms.entries()) {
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
    const pedestrian = pedestrianEnabled(model.scenario);
    const walk = frame?.crosswalks?.[point];
    // With crosswalks, outward from the junction: vehicle lights, crosswalk, stop line, queue (from 40.5).
    const stopLine = pedestrian ? 39.5 : 30, lightDistance = pedestrian ? 31 : 36;
    for (const [direction, port] of model.arms[point].entries()) {
      if (pedestrian) drawCrosswalk(point, direction, walk);
      const start = approach(point, direction, stopLine, 0);
      const end = approach(point, direction, stopLine, roadHalf);
      ctx.beginPath();
      ctx.strokeStyle = '#dfdfdf';
      ctx.moveTo(start.x, start.y); ctx.lineTo(end.x, end.y); ctx.stroke();
      for (const [slot, movements] of model.lane_kinds.entries()) {
        const mark = {0: '↰', 1: '↑', 2: '↱', '0,1': '↰↑'}[movements.join(',')];
        const marker = approach(point, direction, 58, laneOffset(slot));
        ctx.save(); ctx.translate(marker.x, marker.y); ctx.rotate((direction + 1) * -Math.PI / 2);
        ctx.font = '600 ' + Math.min(9, laneWidth) + 'px system-ui'; ctx.textAlign = 'center';
        ctx.fillStyle = '#cacaca'; ctx.fillText(mark, 0, 0, laneWidth); ctx.restore();
        const rightOnly = movements.length === 1 && movements[0] === 2;
        // Free right turns only get a light when crosswalks can stop them.
        if (model.scenario.control && movements.includes(2) && !(pedestrian && rightOnly)) continue;
        const light = approach(point, direction, lightDistance, laneOffset(slot));
        const signalled = model.scenario.control && rightOnly ? true
          : pattern && movements.some(movement => pattern[direction][movement]);
        const permitted = pattern && signalled && !(rightOnly && walk && rightTurnStopped(walk, direction));
        const color = !pattern ? '#939393' : permitted ? '#0BC65B' : '#F44336';
        ctx.beginPath(); ctx.arc(light.x, light.y, Math.min(2.55, laneWidth * .35), 0, Math.PI * 2);
        ctx.fillStyle = color; ctx.fill();
      }
    }
  }
}

function pedestrianEnabled(scenario) {
  return !!scenario?.pedestrian && scenario.pedestrian.enabled !== false;
}

function rightTurnStopped(walk, direction) {
  // A right turn from `direction` leaves through the next side counterclockwise.
  return walk[(direction + 1) % 4]
    || (model.scenario.pedestrian.right_turn_check === 'both' && walk[direction]);
}

const crosswalkNear = 35, crosswalkFar = 38;

function drawCrosswalk(point, direction, walk) {
  const stripe = Math.max(1.2, roadHalf / 13);
  ctx.strokeStyle = '#e6e6e6'; ctx.lineWidth = stripe;
  for (let offset = -roadHalf + stripe; offset < roadHalf; offset += 2 * stripe) {
    const from = approach(point, direction, crosswalkNear, offset), to = approach(point, direction, crosswalkFar, offset);
    ctx.beginPath(); ctx.moveTo(from.x, from.y); ctx.lineTo(to.x, to.y); ctx.stroke();
  }
  // One signal head beside each end of the crosswalk. The two heads that share
  // a corner sit on different legs, far enough apart not to overlap.
  const color = !walk ? '#939393' : walk[direction] ? '#0BC65B' : '#F44336';
  for (const side of [-1, 1]) {
    const {x, y} = approach(point, direction, (crosswalkNear + crosswalkFar) / 2, side * (roadHalf + 4));
    pedestrianSignal(x, y, color);
  }
}

function pedestrianSignal(x, y, color) {
  ctx.fillStyle = '#2b2b2b';
  ctx.beginPath(); ctx.roundRect(x - 2, y - 3.6, 4, 7.2, 1); ctx.fill();
  ctx.fillStyle = color;
  ctx.beginPath(); ctx.arc(x, y - 1.9, .85, 0, Math.PI * 2); ctx.fill();
  ctx.beginPath(); ctx.roundRect(x - .9, y - .8, 1.8, 2.2, .5); ctx.fill();
  ctx.fillRect(x - .9, y + 1, .7, 1.9);
  ctx.fillRect(x + .2, y + 1, .7, 1.9);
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
          outgoing = directions.findIndex(([dx, dy]) => col + dx === nextCol && row + dy === nextRow);
        }
        let source = sources.get(id);
        if (!source && model.starts.has(id)) {
          const [origin, direction] = boundary(model.starts.get(id));
          if (origin === point) {
            const movement = (direction + 3 - outgoing) % 4;
            const lanes = model.lane_kinds.map((moves, slot) => ({moves, slot}))
              .filter(lane => lane.moves.includes(movement)).sort((a, b) => a.moves.length - b.moves.length);
            const offset = laneOffset(lanes[0]?.slot ?? 0);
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
  $('pending').textContent = frame?.pending ?? model.summary.total;
  $('arrival-duration').textContent = frame?.meanArrivalDuration == null ? '—' : frame.meanArrivalDuration.toFixed(2);
  $('step-label').textContent = index + ' / ' + total + ' steps';
  $('seek').max = total; $('seek').value = index; $('seek').disabled = !total;
  const deadlocked = model.summary.deadlocked === true;
  $('seek').classList.toggle('road-blocked', deadlocked);
  $('road-blocked').hidden = !deadlocked;
  $('play').disabled = !total;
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
    progress += (now - previousTime) * playbackSpeed / playbackDelay;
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

function updatePorts(scenario) {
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

function updateLayout(scenario) {
  const selected = new Set(scenario.layout.map(point => point.join(',')));
  for (const key of Object.keys(scenario.intersections ?? {})) {
    if (!selected.has(key)) delete scenario.intersections[key];
  }
  for (const edge of Object.keys(scenario.edge_capacities ?? {})) {
    if (!edge.split('->').every(point => selected.has(point))) delete scenario.edge_capacities[edge];
  }
  $('scenario').value = JSON.stringify(scenario, null, 2);
  updatePorts(scenario);
}

function syncSettings(scenario) {
  setRoadCapacity(roadCapacity(scenario));
  $('grid-rows').value = scenario.rows;
  $('grid-cols').value = scenario.cols;
  $('vehicle-count').value = scenario.vehicle_count ?? Math.max(1, Math.min(10000, scenario.vehicles.length));
  showVehicleCount();
  $('policy').value = scenario.control?.policy ?? 'preset';
  const durations = scenario.control?.durations ?? [scenario.control?.first ?? 1,
    scenario.control?.first ?? 1, scenario.control?.second ?? 1, scenario.control?.second ?? 1];
  const pedestrian = scenario.pedestrian ?? {};
  $('pedestrian').checked = pedestrianEnabled(scenario);
  $('crosswalk-length').value = pedestrian.crosswalk_length ?? 20;
  $('walk-speed').value = String(pedestrian.walk_speed ?? 1);
  $('right-turn-check').value = pedestrian.right_turn_check ?? 'exit';
  stepSeconds = scenario.time_step ?? 2;
  $('time-step').value = stepSeconds;
  $('travel-steps').value = scenario.travel_steps ?? 0;
  showTravelSteps();
  phaseMinimums = minimumPhaseSteps(scenario);
  setPhaseDurations(durations);
  $('scheme').value = scenario.control?.scheme ?? 'paired';
  (scenario.control?.stages ?? [1, 2, 1]).forEach((value, stage) => { $('stage-' + stage).value = value; });
  showPatternSettings();
  showPedestrianSettings(scenario);
  for (const lane of laneKeys) $('lanes-' + lane).value = scenario.lane_counts?.[lane] ?? (lane === 'LS' ? 0 : 1);
  updatePorts(scenario);
}

function showVehicleCount() {
  $('vehicle-count-value').textContent = $('vehicle-count').valueAsNumber.toLocaleString('ko-KR') + '대';
}

// Phases 1 and 2 (through movements) show walk signals on the crossing legs.
const walkPhases = [0, 1];
let phaseMinimums = [1, 1, 1, 1];
let stepSeconds = 2;

function readTimeStep() {
  const value = $('time-step').valueAsNumber;
  if (!Number.isFinite(value) || value < .5 || value > 10) throw new Error('1 step 시간은 0.5~10초 사이로 입력하세요.');
  return value;
}

function readTravelSteps() {
  const value = $('travel-steps').valueAsNumber;
  if (!Number.isInteger(value) || value < 0 || value > 300) throw new Error('연결도로 주행시간은 0~300 step 사이의 정수로 입력하세요.');
  return value;
}

function showTravelSteps() {
  const steps = $('travel-steps').valueAsNumber || 0;
  $('travel-description').textContent = steps
    ? `교차로 사이 도로를 ${stepTime(steps)} 동안 주행한 뒤 정지선에 닿습니다. 주행 중인 차량도 도로 공간을 차지하고, 주행 시간은 대기로 세지 않습니다.`
    : '0 step이면 교차로를 지난 차량이 다음 step에 바로 다음 정지선에 닿습니다.';
}

function stepTime(steps) {
  return steps + ' step · ' + +(steps * stepSeconds).toFixed(2) + '초';
}

function readPedestrian() {
  if (!$('pedestrian').checked) return null;
  const length = $('crosswalk-length').valueAsNumber;
  if (!Number.isFinite(length) || length < 5 || length > 30) throw new Error('횡단보도 길이는 5~30 m 사이로 입력하세요.');
  return {entry_time: 7, crosswalk_length: length, walk_speed: Number($('walk-speed').value),
    right_turn_check: $('right-turn-check').value};
}

function walkSeconds(pedestrian) {
  return (pedestrian.entry_time ?? 7) + (pedestrian.crosswalk_length ?? 20) / (pedestrian.walk_speed ?? 1);
}

function minimumPhaseSteps(scenario) {
  if (!pedestrianEnabled(scenario)) return [1, 1, 1, 1];
  const steps = Math.ceil(walkSeconds(scenario.pedestrian) / (scenario.time_step ?? 2) - 1e-9);
  return phaseLabels.map((_, phase) => walkPhases.includes(phase) ? steps : 1);
}

function showPedestrianSettings(scenario) {
  const enabled = pedestrianEnabled(scenario);
  for (const id of ['crosswalk-length', 'walk-speed', 'right-turn-check']) $(id).disabled = !enabled;
  if (!enabled) {
    $('pedestrian-description').textContent = '끄면 우회전은 신호와 관계없이 진행하고 직진·좌회전 차량에만 양보합니다.';
    return;
  }
  const p = scenario.pedestrian, seconds = walkSeconds(p);
  $('pedestrian-description').textContent = `보행 시간 = 진입 ${p.entry_time ?? 7}초 + ${p.crosswalk_length ?? 20} m ÷ `
    + `${p.walk_speed ?? 1} m/s = ${+seconds.toFixed(2)}초. 1 step = ${scenario.time_step ?? 2}초이므로 직진 현시는 `
    + `최소 ${phaseMinimums[0]} step입니다. 현시가 시작된 뒤 보행 시간 동안 해당 횡단보도로 지나가는 우회전은 멈춥니다.`;
}

function showApproachSettings() {
  const stages = [0, 1, 2].map(stage => $('stage-' + stage).valueAsNumber);
  // The walk signal spans the whole approach phase, so its total must cover the walk time.
  const shortfall = phaseMinimums[0] - stages.reduce((sum, value) => sum + value, 0);
  if (shortfall > 0) stages[1] += shortfall;
  if (stages[0] + stages[1] < 1) stages[1] = 1;
  stages.forEach((value, stage) => {
    $('stage-' + stage).value = value;
    $('stage-value-' + stage).textContent = stepTime(value);
  });
  const total = stages.reduce((sum, value) => sum + value, 0);
  $('stage-description').textContent = `한 방향 ${stepTime(total)}, 네 방향을 한 번씩 돌면 ${stepTime(4 * total)}`
    + (phaseMinimums[0] > 1 ? ` · 보행 시간 때문에 한 방향은 최소 ${stepTime(phaseMinimums[0])}` : '');
  if (total > 100) throw new Error('방향별 패턴의 단계 길이 합은 100 step 이하여야 합니다.');
  return stages;
}

function showPatternSettings() {
  $('pattern-settings').hidden = $('policy').value === 'preset';
  const approach = $('scheme').value === 'approach';
  $('pattern-timing').hidden = approach;
  $('approach-timing').hidden = !approach;
  if (approach) {
    showApproachSettings();
    return;
  }
  const durations = phaseLabels.map((_, phase) => {
    const input = $('phase-' + phase);
    input.min = phaseMinimums[phase];
    if (input.valueAsNumber < phaseMinimums[phase]) input.value = phaseMinimums[phase];
    return input.valueAsNumber;
  });
  const total = durations.reduce((sum, value) => sum + value, 0);
  // The total moves one step per phase at a time; keep its minimum on the same grid as the current total.
  const minimumTotal = phaseMinimums.reduce((sum, value) => sum + value, 0);
  $('duration').step = phaseLabels.length;
  $('duration').min = minimumTotal + (total - minimumTotal) % phaseLabels.length;
  $('duration').value = total;
  $('duration-value').textContent = stepTime(total);
  durations.forEach((value, phase) => {
    $('phase-' + phase).max = Math.max(value, 100 - total + value);
    $('phase-value-' + phase).textContent = stepTime(value);
  });
  $('duration-description').textContent = durations.join(' + ') + ' = ' + stepTime(total)
    + (phaseMinimums[0] > 1 ? ` · 직진 현시는 보행 시간 때문에 최소 ${stepTime(phaseMinimums[0])}` : '');
  if (total > 100) throw new Error('보행 최소 시간을 지키면 네 현시 합계가 100 step을 넘습니다. 횡단보도 길이를 줄이세요.');
}

function setPhaseDurations(durations) {
  durations.forEach((value, phase) => {
    $('phase-' + phase).min = phaseMinimums[phase];
    $('phase-' + phase).max = 97;
    $('phase-' + phase).value = value;
  });
}

function resizeDurations(durations, total) {
  // Added steps go one at a time to the shortest phase, so short phases catch up first and equal
  // phases grow evenly. Removed steps come from the longest phase still above its minimum.
  const resized = [...durations];
  let change = total - resized.reduce((sum, value) => sum + value, 0);
  for (; change > 0; change--) resized[resized.indexOf(Math.min(...resized))]++;
  for (; change < 0; change++) {
    const longest = Math.max(...resized.filter((value, phase) => value > phaseMinimums[phase]));
    resized[resized.findIndex((value, phase) => value === longest && value > phaseMinimums[phase])]--;
  }
  return resized;
}

function updateSettings() {
  try {
    const scenario = readScenario();
    const selected = $('policy').value;
    const pedestrian = readPedestrian();
    stepSeconds = scenario.time_step = readTimeStep();
    const travel = readTravelSteps();
    if (travel) scenario.travel_steps = travel;
    else delete scenario.travel_steps;
    showTravelSteps();
    if (pedestrian) scenario.pedestrian = pedestrian;
    else delete scenario.pedestrian;
    phaseMinimums = minimumPhaseSteps(scenario);
    showPedestrianSettings(scenario);
    showPatternSettings();
    if (selected === 'preset') delete scenario.control;
    else {
      scenario.control = $('scheme').value === 'approach'
        ? {policy: selected, scheme: 'approach', stages: [0, 1, 2].map(stage => $('stage-' + stage).valueAsNumber)}
        : {policy: selected, durations: phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber)};
    }
    scenario.lane_counts = Object.fromEntries(laneKeys.map(lane => [lane, $('lanes-' + lane).valueAsNumber]));
    showPatternSettings();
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

async function post(path, scenarioJSON, fields = {}) {
  reportProgress(null, '서버에 요청을 전달하고 있습니다.', path);
  const response = await fetch('/api/' + path, {
    method: 'POST', headers: {'Content-Type': 'application/json', 'Accept': 'application/x-ndjson'},
    body: '{"scenario":' + scenarioJSON + ',"options":' + JSON.stringify(fields) + '}'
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

async function applyScenario() {
  stop();
  for (const button of ['apply', 'example', 'corridor', 'demo', 'compare']) $(button).disabled = true;
  $('error').textContent = '';
  try {
    const scenario = readScenario();
    const raw = $('scenario').value;
    const data = await post('simulate', raw);
    data.scenario = scenario;
    data.scenarioJSON = raw;
    data.starts = new Map(scenario.vehicles.map(vehicle => [vehicle.id, vehicle.start]));
    const entered = new Map();
    let visited = 0, totalArrivalDuration = 0;
    reportProgress(0, '재생 데이터를 준비하고 있습니다.', 'prepare');
    let lastYield = performance.now();
    for (let frameIndex = 0; frameIndex < data.frames.length; frameIndex++) {
      const frame = data.frames[frameIndex];
      for (const id of frame.spawned) entered.set(id, frame.time);
      for (const id of frame.arrived) {
        visited++;
        totalArrivalDuration += frame.time - entered.get(id) + (scenario.time_step ?? 2);
      }
      frame.visited = visited;
      frame.queued = frame.queues.reduce((sum, queue) => sum + queue[3].length, 0);
      frame.pending = data.summary.total - entered.size;
      frame.meanArrivalDuration = visited ? totalArrivalDuration / visited : null;
      if (performance.now() - lastYield > 12) {
        reportProgress((frameIndex + 1) / data.frames.length, `재생 데이터 준비 ${frameIndex + 1} / ${data.frames.length} steps`);
        await yieldToBrowser();
        lastYield = performance.now();
      }
    }
    model = data;
    renderScene = null;
    renderedPositions.clear();
    setRoadCapacity(roadCapacity(scenario), false);
    const layout = data.rows + ':' + data.cols + ':' + Object.keys(data.patterns).join(';');
    if (camera.layout !== layout) {
      camera.layout = layout;
      fitMap(false);
    }
    syncSettings(scenario);
    $('comparison').textContent = '현재 지도와 차량으로 FIFO·Greedy·고정 순환·Max-Pressure를 비교합니다.';
    showStep(0);
    reportProgress(1, '맵과 재생 데이터 적용 완료');
  } catch (error) {
    $('error').textContent = error.message;
  } finally {
    for (const button of ['apply', 'example', 'corridor', 'demo']) $(button).disabled = false;
    $('compare').disabled = !model;
  }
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
    scenario.vehicle_count = $('vehicle-count').valueAsNumber;
    setUniformCapacity(scenario, $('road-capacity').valueAsNumber);
    const {vehicles} = await post('demo', JSON.stringify(scenario));
    scenario.vehicles = vehicles;
    $('scenario').value = JSON.stringify(scenario, null, 2);
    await apply();
  } catch (error) {
    $('error').textContent = error.message;
  }
}

async function compare() {
  return withProgress('알고리즘 비교', compareAlgorithms, ['compare']);
}

async function compareAlgorithms() {
  const current = model;
  $('compare').disabled = true;
  $('comparison').textContent = '비교 중…';
  try {
    const results = await post('compare', current.scenarioJSON);
    if (current !== model) return;
    const table = document.createElement('table'), header = table.createTHead().insertRow();
    const policies = Object.keys(results);
    for (const title of ['지표', ...policies.map(policy => policyLabels[policy] ?? policy)]) {
      const cell = document.createElement('th');
      cell.scope = 'col'; cell.textContent = title; header.append(cell);
    }
    const number = (value, digits = 1) => value == null ? '—' : value.toFixed(digits);
    const pair = (a, b) => number(a) + ' / ' + number(b);
    const sides = values => ['E', 'N', 'W', 'S'].map(side => number(values[side], Number.isInteger(values[side]) ? 0 : 1)).join(' · ');
    const rows = [
      ['도착 차량', r => r.arrived + ' / ' + r.total],
      ['종료 step', r => r.complete ? String(r.steps) : '미완료 (' + r.steps + ')'],
      ['평균 지체 (초)', r => number(r.metrics.mean_delay)],
      ['평균 대기 (초)', r => number(r.metrics.mean_wait)],
      ['대기 95% / 최대 (초)', r => pair(r.metrics.wait_p95, r.metrics.wait_max)],
      ['최장 연속 정지 95% / 최대 (초)', r => pair(r.metrics.longest_stop_p95, r.metrics.longest_stop_max)],
      ['평균 정지 횟수', r => number(r.metrics.mean_stops, 2)],
      ['처리량 (대/시)', r => number(r.metrics.throughput_per_hour, 0)],
      ['교차로당 통과 (대/시)', r => number(r.metrics.crossings_per_intersection_hour, 0)],
      ['평균 대기열 동·북·서·남 (대)', r => sides(r.metrics.queue_mean)],
      ['최대 대기열 동·북·서·남 (대)', r => sides(r.metrics.queue_max)],
      ['방향별 지체 동·북·서·남 (초)', r => sides(r.metrics.delay_by_direction)],
      ['가장 불리한 방향 (초)', r => r.metrics.worst_direction
        ? sideLabels[r.metrics.worst_direction] + ' ' + number(r.metrics.worst_direction_delay) : '—'],
      ['신호 결정 계산 (ms)', r => number(r.controller?.decide_ms, 1)],
    ];
    const body = table.createTBody();
    for (const [label, read] of rows) {
      const row = body.insertRow();
      const head = document.createElement('th');
      head.scope = 'row'; head.textContent = label; row.append(head);
      for (const policy of policies) row.insertCell().textContent = read(results[policy]);
    }
    $('comparison').replaceChildren(table);
  } catch (error) {
    if (current === model) $('comparison').textContent = error.message;
  } finally {
    if (current === model) $('compare').disabled = false;
  }
}

$('scenario-form').onsubmit = event => { event.preventDefault(); apply(); };
$('example').onclick = () => loadExample('scenario');
$('corridor').onclick = () => loadExample('corridor');
$('compare').onclick = compare;
$('demo').onclick = async () => {
  $('demo').disabled = true;
  try {
    const scenario = readScenario();
    scenario.vehicle_count = $('vehicle-count').valueAsNumber;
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
for (const id of ['policy', 'scheme', 'time-step', 'travel-steps', 'pedestrian', 'crosswalk-length', 'walk-speed', 'right-turn-check',
  ...laneKeys.map(lane => 'lanes-' + lane)]) {
  $(id).onchange = updateSettings;
}
$('duration').oninput = () => {
  const durations = phaseLabels.map((_, phase) => $('phase-' + phase).valueAsNumber);
  setPhaseDurations(resizeDurations(durations, $('duration').valueAsNumber));
  updateSettings();
};
phaseLabels.forEach((_, phase) => { $('phase-' + phase).oninput = updateSettings; });
[0, 1, 2].forEach(stage => { $('stage-' + stage).oninput = updateSettings; });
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
  if (event.button !== 0 || drag) return;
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
  const worldX = (x - camera.x) / camera.zoom, worldY = (y - camera.y) / camera.zoom;
  const delta = event.deltaY * (event.deltaMode === 1 ? 16 : event.deltaMode === 2 ? viewport.height : 1);
  camera.zoom = Math.max(.03, Math.min(16, camera.zoom * Math.exp(-delta * .0015)));
  camera.x = x - worldX * camera.zoom;
  camera.y = y - worldY * camera.zoom;
  repaintMap();
}, {passive: false});
if (matchMedia('(max-width: 760px)').matches) document.querySelector('.settings-panel').open = false;
new ResizeObserver(repaintMap).observe(canvas.parentElement);

async function start() {
  if (location.protocol === 'file:') {
    $('file-help').hidden = false;
    for (const id of ['apply', 'example', 'corridor', 'demo', 'resize-grid', 'add-vehicle']) $(id).disabled = true;
    return;
  }
  await loadExample('scenario');
}
start();
