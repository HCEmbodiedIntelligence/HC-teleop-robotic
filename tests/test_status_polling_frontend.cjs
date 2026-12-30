const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

function setup({ hidden = false, visibilityState = 'visible', stubApi = true } = {}) {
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
  if (stubApi) {
    ctx.api = async url => {
      apiCalls.push(url);
      return { status: 'ok', ros: { state: 'running' } };
    };
  }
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


test('api handles 401 AUTH_REQUIRED by prompting once, posting /api/auth/login, and retrying', async () => {
  const { ctx } = setup({ stubApi: false });
  let authed = false;
  let promptCalls = 0;
  let loginPayloads = [];
  let configCalls = 0;

  ctx.window = {
    prompt: () => {
      promptCalls += 1;
      return 'lan-tok-xyz';
    },
  };
  ctx.fetch = async (url, options = {}) => {
    if (url === '/api/auth/status') {
      return { ok: true, json: async () => ({ authenticated: authed, auth_required: true }) };
    }
    if (url === '/api/auth/login') {
      loginPayloads.push(JSON.parse(options.body));
      authed = true;
      return { ok: true, json: async () => ({ ok: true, authenticated: true }) };
    }
    if (url === '/api/config') {
      configCalls += 1;
      if (!authed) {
        return { ok: false, status: 401, text: async () => JSON.stringify({ code: 'AUTH_REQUIRED' }) };
      }
      return { ok: true, json: async () => ({ server: { port: 7876 } }) };
    }
    return { ok: true, json: async () => ({}) };
  };

  const result = await vm.runInContext("api('/api/config')", ctx);
  assert.equal(promptCalls, 1);
  assert.deepEqual(loginPayloads, [{ token: 'lan-tok-xyz' }]);
  assert.equal(configCalls, 2);
  assert.equal(result.server.port, 7876);
});


test('api opens non-top-layer <dialog> (never showModal so #stopButton stays clickable), handles invalid retry, and succeeds', async () => {
  const { ctx, doc } = setup({ stubApi: false });
  let authed = false;
  let removed = false;
  let shownModal = false;
  const listeners = new Map();
  const childListeners = new Map();
  const children = {
    form: { addEventListener: (ev, fn) => childListeners.set('form:' + ev, fn) },
    '#hcAuthTokenInput': { value: '', focused: false, focus() { this.focused = true; }, addEventListener: (ev, fn) => childListeners.set('input:' + ev, fn) },
    '#hcAuthError': { textContent: '' },
    '#hcAuthSubmit': { disabled: false },
    '#hcAuthClose': { addEventListener: (ev, fn) => childListeners.set('close:' + ev, fn) },
    '#hcAuthCancel': { addEventListener: (ev, fn) => childListeners.set('cancel:' + ev, fn) },
  };
  const fakeDialog = {
    open: false,
    style: {},
    attrs: {},
    setAttribute(k, v) { this.attrs[k] = v; },
    showModal() { this.open = true; shownModal = true; },
    close() { this.open = false; },
    remove() { removed = true; },
    addEventListener: (ev, fn) => listeners.set(ev, fn),
    querySelector: sel => children[sel] || null,
  };
  doc.body = { appendChild() {} };
  doc.createElement = tag => (tag === 'dialog' ? fakeDialog : {});
  ctx.fetch = async (url, options = {}) => {
    if (url === '/api/auth/status') return { ok: true, json: async () => ({ authenticated: authed }) };
    if (url === '/api/auth/login') {
      const body = JSON.parse(options.body);
      if (body.token !== 'good-tok') return { ok: false, status: 401, json: async () => ({ ok: false }) };
      authed = true;
      return { ok: true, json: async () => ({ ok: true, authenticated: true }) };
    }
    if (url === '/api/config') {
      if (!authed) return { ok: false, status: 401, text: async () => JSON.stringify({ code: 'AUTH_REQUIRED' }) };
      return { ok: true, json: async () => ({ server: { port: 7876 } }) };
    }
    return { ok: true, json: async () => ({}) };
  };

  const pending = vm.runInContext("api('/api/config')", ctx);
  await new Promise(r => setImmediate(r));
  assert.equal(fakeDialog.open, true);
  assert.equal(shownModal, false, 'must never call showModal() which makes #stopButton HTML5 inert');
  assert.equal(fakeDialog.attrs['aria-labelledby'], 'hcAuthTitle');
  assert.equal(fakeDialog.attrs['aria-modal'], 'true');

  // Wrong token keeps modal open and shows error message
  children['#hcAuthTokenInput'].value = 'bad-tok';
  await childListeners.get('form:submit')({ preventDefault() {} });
  assert.match(children['#hcAuthError'].textContent, /令牌无效/);
  assert.equal(removed, false);

  // Input clears error, valid token logs in, closes & removes dialog, and retries /api/config
  childListeners.get('input:input')();
  assert.equal(children['#hcAuthError'].textContent, '');
  children['#hcAuthTokenInput'].value = 'good-tok';
  await childListeners.get('form:submit')({ preventDefault() {} });
  const result = await pending;
  assert.equal(result.server.port, 7876);
  assert.equal(removed, true);
});


test('renderTeleopStatus displays 运动学正常 and 保持 instead of internal IK 重新武装 or version jargon', () => {
  const { ctx, elements } = setup();

  ctx.renderTeleopStatus({
    payload: {
      data: JSON.stringify({
        enabled: true,
        backend: 'v23',
        control_source: 'vr',
        mode: 'ik_rearming',
        feedback_fresh: true,
        left_clutch: false,
        right_clutch: false,
        generic_controller: {
          solver_fresh: true,
          cpp_full_body: true,
          rearm_state: 'homing',
          clutch_hold: true,
        },
      }),
    },
  });
  assert.equal(elements.get('#teleopBackend').textContent, '运动学正常');
  assert.equal(elements.get('#teleopMode').textContent, '保持');

  ctx.renderTeleopStatus({
    payload: {
      data: JSON.stringify({
        enabled: true,
        backend: 'v23',
        control_source: 'vr',
        mode: 'ik_rearming',
        feedback_fresh: true,
        generic_controller: {
          solver_fresh: true,
          cpp_full_body: true,
          rearm_state: 'wait_release',
        },
      }),
    },
  });
  assert.equal(elements.get('#teleopBackend').textContent, '运动学正常');
  assert.equal(elements.get('#teleopMode').textContent, '请松开右 Grip');

  ctx.renderTeleopStatus({
    payload: {
      data: JSON.stringify({
        enabled: false,
        backend: 'v23',
        control_source: 'motion',
        mode: 'hold',
        feedback_fresh: true,
        generic_controller: { solver_fresh: false, cpp_full_body: false },
      }),
    },
  });
  assert.equal(elements.get('#teleopBackend').textContent, '运动学待机');
  assert.equal(elements.get('#teleopMode').textContent, '已停用');

  ctx.renderTeleopStatus({
    payload: {
      data: JSON.stringify({
        enabled: true,
        backend: 'v23',
        control_source: 'vr',
        mode: 'ik_rearming',
        feedback_fresh: false,
        generic_controller: { solver_fresh: false, cpp_full_body: false, rearm_state: 'wait_solver' },
      }),
    },
  });
  assert.equal(elements.get('#teleopBackend').textContent, '运动学未响应');
  assert.equal(elements.get('#teleopMode').textContent, '等待运动学就绪');
});
