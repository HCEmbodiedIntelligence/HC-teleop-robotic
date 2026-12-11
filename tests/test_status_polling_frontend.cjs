const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function setup({ hidden = false, visibilityState = 'visible' } = {}) {
  const elements = new Map();
  const get = key => {
    if (!elements.has(key)) elements.set(key, { textContent: '', className: '', disabled: false, value: '' });
    return elements.get(key);
  };
  const listeners = new Map();
  const intervals = [];
  let nextIntervalId = 1;
  const apiCalls = [];
  const sockets = [];
  const renderedStatuses = [];

  class FakeWebSocket {
    constructor(url) {
      this.url = url;
      this.readyState = 0;
      sockets.push(this);
    }
    send() {}
    close() { this.readyState = 3; }
  }

  const doc = {
    hidden,
    visibilityState,
    querySelector: get,
    querySelectorAll: () => [],
    addEventListener: (name, fn) => listeners.set(name, fn),
  };

  const ctx = vm.createContext({
    document: doc,
    location: { protocol: 'http:', host: '127.0.0.1:7876', hash: '#overview' },
    WebSocket: FakeWebSocket,
    Date,
    setTimeout: () => 1,
    clearTimeout: () => {},
    setInterval: (fn, delay) => {
      const entry = { id: nextIntervalId++, fn, delay, cleared: false };
      intervals.push(entry);
      return entry.id;
    },
    clearInterval: id => {
      const entry = intervals.find(item => item.id === id);
      if (entry) entry.cleared = true;
    },
  });

  const src = fs.readFileSync(path.join(__dirname, '../middleware/core/static/app.js'), 'utf8').replace(/init\(\);\s*$/, '');
  vm.runInContext(src, ctx);
  ctx.renderStatus = data => renderedStatuses.push(data);
  ctx.toast = () => {};
  ctx.api = async url => {
    apiCalls.push(url);
    return { status: 'ok', ros: { state: 'running' } };
  };
  ctx.updateDatasetPolling = () => {};
  return { ctx, doc, listeners, intervals, apiCalls, sockets, renderedStatuses, elements };
}

test('WS connected and status pushes update UI and stop fallback /api/status interval', async () => {
  const { ctx, intervals, apiCalls, sockets, renderedStatuses } = setup();
  vm.runInContext('connectWebSocket(); updateStatusPolling({ immediate: true });', ctx);
  await new Promise(r => setImmediate(r));
  assert.deepEqual(apiCalls, ['/api/status']);
  assert.equal(intervals.filter(i => !i.cleared && i.delay === 3000).length, 1);

  // WS opens -> fallback polling interval is cleared
  sockets[0].onopen();
  assert.equal(intervals.filter(i => !i.cleared && i.delay === 3000).length, 0);

  // WS connected & status messages call renderStatus without hitting /api/status
  sockets[0].onmessage({ data: JSON.stringify({ kind: 'connected', payload: { seq: 1 } }) });
  sockets[0].onmessage({ data: JSON.stringify({ kind: 'status', payload: { seq: 2 } }) });
  assert.equal(renderedStatuses.length, 3);
  assert.equal(renderedStatuses[1].seq, 1);
  assert.equal(renderedStatuses[2].seq, 2);
  assert.deepEqual(apiCalls, ['/api/status']);
});

test('WS disconnect enables 3000ms fallback polling only when page is visible; hidden tab stops polling', async () => {
  const { ctx, doc, intervals, apiCalls, sockets } = setup();
  vm.runInContext('connectWebSocket(); updateStatusPolling({ immediate: true });', ctx);
  await new Promise(r => setImmediate(r));
  sockets[0].onopen();
  assert.equal(intervals.filter(i => !i.cleared).length, 0);

  // WS closes while visible -> degraded 3000ms polling starts
  sockets[0].onclose();
  const active = intervals.filter(i => !i.cleared);
  assert.equal(active.length, 1);
  assert.equal(active[0].delay, 3000);

  await active[0].fn();
  assert.equal(apiCalls.length, 2);

  // Tab hidden -> polling clears and status messages are ignored
  doc.hidden = true;
  doc.visibilityState = 'hidden';
  vm.runInContext('updateStatusPolling({ immediate: isPageVisible() });', ctx);
  assert.equal(intervals.filter(i => !i.cleared).length, 0);

  // WS status messages received while hidden are skipped until visible again
  sockets[0].onmessage({ data: JSON.stringify({ kind: 'status', payload: { seq: 99 } }) });

  // Switching back to visible triggers immediate refresh and resumes degraded polling
  doc.hidden = false;
  doc.visibilityState = 'visible';
  vm.runInContext('updateStatusPolling({ immediate: isPageVisible() });', ctx);
  await new Promise(r => setImmediate(r));
  assert.equal(apiCalls.length, 3);
  assert.equal(intervals.filter(i => !i.cleared && i.delay === 3000).length, 1);
});
