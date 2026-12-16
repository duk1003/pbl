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
  const input = JSON.parse(readFileSync(__dirname + '/test_inputs/complex__minimal__high.json', 'utf8'));
  const entries = JSON.parse(readFileSync(__dirname + '/test_inputs/index.json', 'utf8'))
    .filter(item => item.scenario_id === input.test_case.scenario_id);
  const entry = entries.find(item => item.id === input.test_case.id);
  h.context.testEntries = entries;
  h.context.fetch = async url => {
    assert.equal(url, '/api/test-inputs/complex__minimal__high');
    return {ok: true, json: async () => structuredClone(input)};
  };
  h.run('testCases = testEntries');
  h.element('test-network').value = 'complex';
  h.element('test-network').onchange();
  assert.match(h.element('test-detail').textContent, /2대/);
  h.element('test-demand').value = entry.id;
  h.element('test-demand').onchange();
  assert.match(h.element('test-detail').textContent, /8대/);
  h.element('policy').value = 'mpc_greedy';
  h.element('planned-green').value = 3;
  h.element('mpc-horizon').value = 2;
  await h.element('test-load').onclick();
  const requested = JSON.parse(h.run('JSON.stringify(requests[0].scenario)'));
  assert.deepEqual(requested.vehicles, input.vehicles);
  assert.deepEqual(requested.layout, input.layout);
  assert.equal(requested.control.policy, 'mpc_greedy');
  assert.equal(requested.control.planned_green_steps, 22);
  assert.equal(h.element('step-limit').value, entry.recommended_max_steps);
  assert.match(h.element('test-active').textContent, /기능 확인/);
});

test('comparison can select all policies or only the four baseline policies', () => {
  const h = harness(base);
  h.element('compare-all').onclick();
  assert.equal(h.element('compare-policy-mpc_greedy').checked, true);
  assert.equal(h.element('compare-policy-dp_full_phases').checked, true);
  assert.equal(h.element('compare-policy-dp_greedy_full_phases').checked, true);
  assert.equal(h.element('compare-policy-bucheon_tod').checked, true);
  h.element('compare-quick').onclick();
  assert.equal(h.element('compare-policy-mpc_greedy').checked, false);
  assert.equal(h.element('compare-policy-max_pressure').checked, true);
});

test('full-phase DP policies use planned green timing in the scenario editor', () => {
  for (const policy of ['dp_full_phases', 'dp_greedy_full_phases']) {
    const h = harness(base);
    h.element('policy').value = policy;
    h.element('planned-green').value = 5;
    h.run('updateSettings()');
    assert.deepEqual(JSON.parse(h.element('scenario').value).control, {policy, planned_green_steps: 22});
    assert.equal(h.element('advanced-settings').hidden, false);
    assert.equal(h.element('mpc-horizon-label').hidden, true);
  }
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
