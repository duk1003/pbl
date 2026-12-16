const {test} = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const vm = require('node:vm');

function harness(scenario) {
  const elements = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      value: '', textContent: '', dataset: {}, hidden: true, disabled: false,
      clientWidth: 1200, clientHeight: 800, open: true,
      classList: {toggle() {}},
      get valueAsNumber() { return Number(this.value); },
      getContext: () => ({}), addEventListener() {}, setAttribute() {},
      removeAttribute() {}, focus() {}, replaceChildren() {},
      getBoundingClientRect: () => ({right: 320, height: 100}),
    });
    return elements.get(id);
  }
  const context = vm.createContext({
    document: {getElementById: element, querySelector: element,
      createElement: () => ({}), activeElement: null},
    matchMedia: () => ({matches: false}), Image: class {},
    ResizeObserver: class { observe() {} },
    location: {protocol: 'http:'}, devicePixelRatio: 1,
    performance, setTimeout: callback => { callback(); },
    cancelAnimationFrame() {}, requestAnimationFrame() {},
  });
  const source = readFileSync(__dirname + '/app.js', 'utf8');
  vm.runInContext(readFileSync(__dirname + '/geographic.js', 'utf8'), context);
  vm.runInContext(source.replace(/start\(\);\s*$/, ''), context);
  vm.runInContext(`
    var requests = [], displayed = null, fitted = 0;
    post = async (path, raw) => {
      const scenario = JSON.parse(raw);
      requests.push({path, scenario});
      return {rows: scenario.rows, cols: scenario.cols,
        patterns: Object.fromEntries(selectedPoints(scenario).map(p => [p.join(','), []])),
        frames: [], summary: {total: scenario.vehicles.length}};
    };
    fitMap = () => { fitted++; };
    drawMap = () => { displayed = [model.rows, model.cols, Object.keys(model.patterns).length]; };
  `, context);
  element('scenario').value = JSON.stringify(scenario);
  return {element, context, run: code => vm.runInContext(code, context)};
}

const base = {rows: 2, cols: 3, vehicles: [
  {id: 'A', start: 'W1', destination: 'E1', path: ['1,0->1,1', '1,1->1,2']},
]};

test('test input loads its demand, settings and step limit with the selected policy', async () => {
  const h = harness(base);
  const input = JSON.parse(readFileSync(__dirname + '/test_inputs/complex__minimal.json', 'utf8'));
  const entry = JSON.parse(readFileSync(__dirname + '/test_inputs/index.json', 'utf8'))
    .find(item => item.id === input.test_case.id);
  h.context.testEntry = entry;
  h.context.fetch = async url => {
    assert.equal(url, '/api/test-inputs/complex__minimal');
    return {ok: true, json: async () => structuredClone(input)};
  };
  h.run('testCases = [testEntry]');
  h.element('test-network').value = 'complex';
  h.element('test-network').onchange();
  assert.match(h.element('test-detail').textContent, /2대/);
  h.element('policy').value = 'mpc_greedy';
  h.element('planned-green').value = 3;
  h.element('mpc-horizon').value = 2;
  await h.element('test-load').onclick();
  const requested = JSON.parse(h.run('JSON.stringify(requests[0].scenario)'));
  assert.deepEqual(requested.vehicles, input.vehicles);
  assert.deepEqual(requested.layout, input.layout);
  assert.equal(requested.control.policy, 'mpc_greedy');
  assert.equal(h.element('step-limit').value, entry.recommended_max_steps);
  assert.match(h.element('test-active').textContent, /기능 확인/);
});

test('comparison can select all policies or only the four baseline policies', () => {
  const h = harness(base);
  h.element('compare-all').onclick();
  assert.equal(h.element('compare-policy-mpc_greedy').checked, true);
  assert.equal(h.element('compare-policy-bucheon_tod').checked, true);
  h.element('compare-quick').onclick();
  assert.equal(h.element('compare-policy-mpc_greedy').checked, false);
  assert.equal(h.element('compare-policy-max_pressure').checked, true);
});

test('a saved MPC variant is shown as the unified Greedy policy', () => {
  const h = harness({...base, control: {policy: 'mpc_max_pressure'}});
  h.run('syncSettings(readScenario())');
  assert.equal(h.element('policy').value, 'mpc_greedy');
});

for (const [rows, cols] of [[4, 5], [1, 1], [3, 2]]) {
  test(`size button applies ${rows} x ${cols} to the displayed model`, async () => {
    const h = harness(base);
    h.element('grid-rows').value = rows;
    h.element('grid-cols').value = cols;
    await h.element('resize-grid').onclick();
    assert.deepEqual(Array.from(h.run('displayed')), [rows, cols, rows * cols]);
    assert.equal(h.run('requests.length'), 1);
    assert.equal(h.run('requests[0].path'), 'simulate');
    assert.equal(h.run('model.scenario.vehicles.length'), 0);
    assert.equal(h.run('fitted'), 1);
    assert.equal(h.element('progress-overlay').hidden, true);
    assert.equal(h.element('operation-progress').value, 100);
    assert.equal(h.element('error').textContent, '');
  });
}

test('applying the same size preserves vehicles', async () => {
  const h = harness(base);
  h.element('grid-rows').value = 2;
  h.element('grid-cols').value = 3;
  await h.element('resize-grid').onclick();
  assert.equal(h.run('model.scenario.vehicles.length'), 1);
});

test('invalid size leaves the scenario unchanged and closes progress', async () => {
  const h = harness(base);
  const original = h.element('scenario').value;
  h.element('grid-rows').value = 0;
  h.element('grid-cols').value = 3;
  await h.element('resize-grid').onclick();
  assert.equal(h.element('scenario').value, original);
  assert.equal(h.run('requests.length'), 0);
  assert.match(h.element('error').textContent, /양의 정수/);
  assert.equal(h.element('progress-overlay').hidden, true);
});

test('shrinking a sparse layout keeps surviving points and removes stale settings', async () => {
  const h = harness({...base, layout: [[0, 1], [1, 2]],
    intersections: {'0,1': {}, '1,2': {}}, edge_capacities: {'0,1->1,2': [1, 1, 1]}});
  h.element('grid-rows').value = 1;
  h.element('grid-cols').value = 2;
  await h.element('resize-grid').onclick();
  assert.equal(h.run('JSON.stringify(model.scenario.layout)'), '[[0,1]]');
  assert.equal(h.run('JSON.stringify(model.scenario.intersections)'), '{"0,1":{}}');
  assert.equal(h.run('JSON.stringify(model.scenario.edge_capacities)'), '{}');
});

test('editing geographic signal timing preserves directional lanes and uses seconds', () => {
  const scenario = {geographic: {ports: {}}, edge_lanes: {'road:forward': ['S', 'LS']}, vehicles: [],
    control: {policy: 'max_pressure', pattern: 'none', green_seconds: 12, all_red_seconds: 2}};
  const h = harness(scenario);
  h.run('syncSettings(readScenario())');
  h.element('adaptive-first').value = 18;
  h.element('adaptive-first').onchange();
  const updated = JSON.parse(h.element('scenario').value);
  assert.equal(updated.control.green_seconds, 18);
  assert.equal('all_red_seconds' in updated.control, false);
  assert.equal(updated.control.policy, 'max_pressure');
  assert.deepEqual(updated.edge_lanes, scenario.edge_lanes);
  assert.equal(h.element('grid-dimensions').hidden, true);
  assert.equal(h.element('adaptive-settings').hidden, false);
});

test('vehicle color follows time since spawn over the longest trip in the replay', () => {
  const h = harness(base);
  h.run(`model = {scenario: {time_step: 2}, geometry: {}, frames: [
    {time: 0, spawned: ['A'], moved: [], queues: []},
    {time: 2, spawned: ['B'], moved: [['A', 'x']], queues: []},
    {time: 4, spawned: [], moved: [['A', 'y:out']], queues: [], arrived: ['A']},
    {time: 6, spawned: [], moved: [], queues: []},
    {time: 8, spawned: [], moved: [], queues: []},
    {time: 10, spawned: [], moved: [], queues: []},
  ]}; recordTrips(model);`);
  const at = (id, step) => h.run(`index = ${step}; [elapsedSteps('${id}'), vehicleColor('${id}')].join(' ')`);
  assert.equal(h.run('model.maxElapsedSteps'), 4);
  assert.equal(at('B', 1), '0 rgb(0,255,0)');
  assert.equal(at('A', 1), '0 rgb(0,255,0)');
  assert.equal(at('A', 2), '1 rgb(64,191,0)');
  assert.equal(at('A', 6), '2 rgb(128,128,0)');
  assert.equal(at('B', 6), '4 rgb(255,0,0)');
  h.run('model.geometry = null; recordTrips(model);');
  assert.equal(h.run('model.maxElapsedSteps'), 5);
  assert.equal(at('A', 3), '3 rgb(153,102,0)');
  h.run('model.frames = []; recordTrips(model); index = 0;');
  assert.equal(h.run("vehicleColor('A')"), 'rgb(0,255,0)');
});

test('hover finds a rotated vehicle under the pointer and ignores empty road', () => {
  const h = harness(base);
  h.run(`model = {lane_kinds: [[0], [1], [2]]}; camera.x = 10; camera.y = 20; camera.zoom = 2;
    renderedPositions = new Map([['A', {x: 50, y: 50, angle: Math.PI / 2}]]);`);
  assert.equal(h.run('vehicleAt(110, 130)'), 'A');
  assert.equal(h.run('vehicleAt(122, 120)'), null);
});

test('true-scale map keeps every car continuous, on the road and drawn once', () => {
  const h = harness(base);
  const at = (x, y) => [37 + y / 111195, 127 + x / 88804];
  const geographic = {nodes: {J: at(0, 0)}, roads: [], stop_setback_m: {'W:in': 17, 'E:in': 17}, lane_width_m: 3,
    ports: {W: {node: 'J', shape: [at(0, 0), at(-30, 0)], display_shape: [at(0, 0), at(-160, 0)]},
      E: {node: 'J', shape: [at(0, 0), at(30, 0)], display_shape: [at(0, 0), at(160, 0)]}}};
  const frame = (time, moved, queued, transit) => ({time, moved, transit, spawned: [], phases: {J: 0},
    queues: queued.length ? [['J', 0, 1, queued]] : []});
  h.context.geographic = geographic;
  h.context.frames = [frame(0, [], [], [['A', 'W:in', 0, 1], ['B', 'W:in', 0, 1]]), frame(1, [], ['A', 'B'], []),
    frame(2, [['A', 'E:out']], ['B'], [['A', 'E:out', 2, 0]]), frame(3, [['B', 'E:out']], [], [['A', 'E:out', 2, 0], ['B', 'E:out', 3, 0]]),
    ...Array.from({length: 20}, (_, i) => frame(4 + i, [], [], []))];
  h.run(`model = {scenario: {geographic}, frames, time_step_seconds: 1, trips: new Map(), geometry: {
    edges: {'W:in': [...geographic.ports.W.shape].reverse(), 'W:out': geographic.ports.W.shape,
      'E:in': [...geographic.ports.E.shape].reverse(), 'E:out': geographic.ports.E.shape},
    travel_seconds: {'W:in': [1], 'W:out': [3.6], 'E:in': [1], 'E:out': [3.6]},
    edge_lane_counts: {'W:in': 3, 'W:out': 1, 'E:in': 3, 'E:out': 1}, incoming_edges: {J: ['W:in', 'E:in']}}};
  `);
  const result = JSON.parse(h.run(`(() => {
    const layout = realScaleLayout(geographicView(model.geometry)), problems = [];
    let previous = new Map(), exited = false;
    for (index = 2; index <= frames.length; index++) for (const part of [0, .25, .5, .75]) {
      const {vehicles} = realVehiclePositions(layout, frameAt(index), frameAt(index).time + part);
      const current = new Map(vehicles.map(({id, position}) => [id, position]));
      if (current.size !== vehicles.length) problems.push('duplicate');
      for (const [id, p] of current) {
        const q = previous.get(id);
        if (q && Math.hypot(p.x - q.x, p.y - q.y) / layout.meter > 8) problems.push([index, part, id]);
      }
      if (previous.size && !current.size) exited = true;
      previous = current;
    }
    return JSON.stringify({problems, exited, left: previous.size});
  })()`));
  assert.deepEqual(result, {problems: [], exited: true, left: 0});
});

test('cars turning into a nearly empty road together are all drawn, and only a full road hides any', () => {
  const h = harness(base);
  const at = (x, y) => [37 + y / 111195, 127 + x / 88804];
  const shape = [at(0, 0), at(300, 0)];
  h.context.geographic = {nodes: {A: at(0, 0), B: at(300, 0)}, roads: [], stop_setback_m: {'A-B:forward': 32, 'A-B:backward': 32}, ports: {}};
  h.run(`model = {scenario: {geographic}, time_step_seconds: 1, trips: new Map(), geometry: {
    edges: {'A-B:forward': ${JSON.stringify(shape)}, 'A-B:backward': ${JSON.stringify([...shape].reverse())}},
    travel_seconds: {'A-B:forward': [22], 'A-B:backward': [22]}, edge_lane_counts: {'A-B:forward': 1, 'A-B:backward': 1},
    incoming_edges: {A: ['A-B:backward'], B: ['A-B:forward']}}};`);
  const drawn = (queued, driving, time) => JSON.parse(h.run(`model.frames = [{time: ${time}, moved: [], transit: ${JSON.stringify(driving)},
    queues: [['B', 0, 0, ${JSON.stringify(queued)}]]}]; model.departures = null; index = 1;
    (() => { const {vehicles, extra} = realVehiclePositions(realScaleLayout(geographicView(model.geometry)), model.frames[0], ${time});
      return JSON.stringify([vehicles.length, extra.map(item => item.count)]); })()`));
  const convoy = Array.from({length: 6}, (_, i) => ['C' + i, 'A-B:forward', i, 0]);
  for (let time = 5; time <= 20; time++) assert.deepEqual(drawn([], convoy, time), [6, []]);
  const [visible, hidden] = drawn(Array.from({length: 60}, (_, i) => 'Q' + i), [], 5);
  assert.equal(visible + hidden[0], 60);
  assert.ok(visible >= 35 && visible <= 41);
});

test('a road widens by splitting its shared lanes', () => {
  const h = harness({...base});
  const offsets = h.run(`(() => {
    const layout = {pitch: 10, widening: {road: {lanes: 2, feeders: [0, 0, 1, 1], taper: 100, full: 120}}};
    return [0, 1, 2, 3].map(lane => [50, 110, 150].map(distance => realLaneOffset(layout, 'road', lane, distance)));
  })()`);
  assert.deepEqual(JSON.parse(JSON.stringify(offsets)), [[5, 5, 5], [5, 10, 15], [15, 20, 25], [15, 25, 35]]);
});

test('lane discharge interval defaults to two seconds and is stored in the scenario', () => {
  const h = harness({...base});
  h.run('syncSettings(readScenario())');
  assert.equal(h.element('discharge-seconds').value, 2);
  Object.assign(h.element('discharge-seconds'), {value: 1.5, validity: {valid: true}});
  h.element('discharge-seconds').onchange();
  assert.equal(JSON.parse(h.element('scenario').value).discharge_seconds, 1.5);
  assert.equal(h.element('dp-search-scale').value, 1);
  Object.assign(h.element('dp-search-scale'), {value: 10, validity: {valid: true}});
  h.element('dp-search-scale').onchange();
  assert.equal(JSON.parse(h.element('scenario').value).dp_search_scale, 10);
});
