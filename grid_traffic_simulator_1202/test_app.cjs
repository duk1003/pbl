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
