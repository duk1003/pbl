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
    control: {policy: 'max_pressure', pattern: 'none', green_seconds: 12, all_red_seconds: 2,
      starvation_steps: 10, starvation_seconds: 10}};
  const h = harness(scenario);
  h.run('syncSettings(readScenario())');
  h.element('adaptive-first').value = 18;
  h.element('adaptive-first').onchange();
  const updated = JSON.parse(h.element('scenario').value);
  assert.equal(updated.control.green_seconds, 18);
  assert.equal(updated.control.all_red_seconds, 2);
  assert.equal(updated.control.policy, 'max_pressure');
  assert.equal('starvation_steps' in updated.control, false);
  assert.equal('starvation_seconds' in updated.control, false);
  assert.deepEqual(updated.edge_lanes, scenario.edge_lanes);
  assert.equal(h.element('grid-dimensions').hidden, true);
  assert.equal(h.element('adaptive-settings').hidden, false);
});

test('Bucheon control keeps edited trips and exposes its own clock on a grid', () => {
  const h = harness(base);
  h.run('syncSettings(readScenario())');
  h.element('policy').value = 'bucheon_tod';
  h.element('bucheon-start').value = '17:30';
  h.run('updateSettings()');
  const scenario = JSON.parse(h.element('scenario').value);
  assert.deepEqual(scenario.control, {policy: 'bucheon_tod', start_time: '17:30'});
  assert.deepEqual(scenario.vehicles, base.vehicles);
  assert.equal(h.element('bucheon-settings').hidden, false);
  assert.equal(h.element('adaptive-settings').hidden, true);
  h.run('syncSettings(readScenario())');
  assert.equal(h.element('vehicle-count').disabled, false);
});

test('algorithm-only pattern keeps the selected grid algorithm', () => {
  const h = harness({...base, control: {policy: 'max_pressure', pattern: 'separate', first: 3, second: 2}});
  h.run('syncSettings(readScenario())');
  h.element('adaptive-pattern').value = 'algorithm_only';
  h.element('adaptive-pattern').onchange();
  assert.deepEqual(JSON.parse(h.element('scenario').value).control,
    {policy: 'max_pressure', pattern: 'algorithm_only', first: 3, second: 2});
  assert.equal(h.element('adaptive-settings').hidden, false);
  assert.equal(h.element('first-phase-label').hidden, true);
  assert.equal(h.element('second-phase-label').hidden, true);
});

test('algorithm-only pattern hides geographic timing and restores it on switching back', () => {
  const h = harness({geographic: {ports: {}}, vehicles: [],
    control: {policy: 'greedy', pattern: 'none', green_seconds: 8, all_red_seconds: 3}});
  h.run('syncSettings(readScenario())');
  h.element('adaptive-pattern').value = 'algorithm_only';
  h.element('adaptive-pattern').onchange();
  assert.equal(JSON.parse(h.element('scenario').value).control.policy, 'greedy');
  assert.equal(h.element('clearance-label').hidden, true);

  h.run('syncSettings(readScenario())');
  assert.equal(h.element('adaptive-pattern').value, 'algorithm_only');
  h.element('adaptive-pattern').value = 'none';
  h.element('adaptive-pattern').onchange();
  const {control} = JSON.parse(h.element('scenario').value);
  assert.equal(control.green_seconds, 8);
  assert.equal(control.all_red_seconds, 3);
  assert.equal(h.element('clearance-label').hidden, false);
});

test('loading the Max Pressure example preserves its fixed demand and road capacity', async () => {
  const h = harness(base);
  const raw = readFileSync(__dirname + '/max_pressure_example.json', 'utf8');
  h.context.fetch = async url => {
    assert.equal(url, '/api/max-pressure-example');
    return {ok: true, text: async () => raw};
  };
  await h.element('max-pressure-example').onclick();
  assert.equal(h.run('requests.length'), 1);
  assert.equal(h.run('requests[0].path'), 'simulate');
  assert.deepEqual(JSON.parse(h.run('JSON.stringify(requests[0].scenario)')), JSON.parse(raw));
});
