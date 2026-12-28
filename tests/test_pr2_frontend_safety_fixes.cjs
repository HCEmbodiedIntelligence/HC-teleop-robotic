const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { JSDOM } = require('jsdom');

const APP_JS = fs
  .readFileSync(path.join(__dirname, '..', 'middleware', 'core', 'static', 'app.js'), 'utf8')
  .replace(/init\(\);\s*$/, '');

function createAppHarness() {
  const dom = new JSDOM(
    `<!doctype html><html><body>
      <button id="stopButton" class="danger">紧急停止</button>
      <span id="connectionDot"></span>
      <span id="connectionText"></span>
      <div id="toast"></div>
      <div id="globalBlockerBanner" class="hidden"></div>
    </body></html>`,
    { url: 'http://127.0.0.1:7876/' },
  );
  const { window } = dom;
  const { document } = window;
  const sockets = [];
  const apiCalls = [];
  const timers = [];
  let nativeConfirmCalled = false;

  class FakeWebSocket {
    constructor(url) {
      this.url = url;
      this.readyState = 1;
      sockets.push(this);
    }
    send() {}
    close() {
      this.readyState = 3;
    }
  }

  window.confirm = () => {
    nativeConfirmCalled = true;
    return true;
  };
  const showModalCalls = [];
  if (window.HTMLDialogElement && window.HTMLDialogElement.prototype) {
    window.HTMLDialogElement.prototype.showModal = function () {
      showModalCalls.push(this.id || 'dialog');
    };
  }

  const ctx = vm.createContext({
    window,
    document,
    console,
    Date,
    setTimeout: (fn, delay) => {
      const id = { fn, delay, cleared: false };
      timers.push(id);
      return id;
    },
    clearTimeout: id => {
      if (id) id.cleared = true;
    },
    setInterval: (fn, delay) => {
      const id = { fn, delay, cleared: false };
      timers.push(id);
      return id;
    },
    clearInterval: id => {
      if (id) id.cleared = true;
    },
    Event: window.Event,
    CustomEvent: window.CustomEvent,
    AbortController,
    WebSocket: FakeWebSocket,
    location: window.location,
    localStorage: window.localStorage,
    fetch: async (url, options = {}) => {
      apiCalls.push({ url, options });
      return {
        ok: true,
        status: 200,
        text: async () => JSON.stringify({ ok: true, message: 'ok' }),
      };
    },
  });
  ctx.globalThis = ctx;
  ctx.self = ctx;

  vm.runInContext(APP_JS, ctx);
  vm.runInContext(`refreshStatus = async () => {};`, ctx);
  return {
    dom,
    window,
    document,
    ctx,
    sockets,
    apiCalls,
    showModalCalls,
    wasNativeConfirmCalled: () => nativeConfirmCalled,
  };
}

test('clear_arms and restart_control use non-blocking openSafeConfirmDialog (never window.confirm or showModal)', async () => {
  const harness = createAppHarness();
  const { document, ctx, apiCalls, showModalCalls, wasNativeConfirmCalled } = harness;

  // Trigger clear_arms action
  const clearPromise = vm.runInContext(`executeBlockerAction('clear_arms')`, ctx);
  await new Promise(r => setImmediate(r));

  const dlg = document.getElementById('hcSafeConfirmDialog');
  assert.ok(dlg, 'expected non-top-layer #hcSafeConfirmDialog to be mounted');
  assert.equal(wasNativeConfirmCalled(), false, 'must never invoke blocking window.confirm()');
  assert.equal(showModalCalls.length, 0, 'must never invoke top-layer dialog.showModal()');
  assert.equal(document.body.classList.contains('hc-dialog-open'), true, 'body.hc-dialog-open elevates #stopButton');

  // Cancel first -> no POST should fire
  document.getElementById('hcSafeConfirmCancel').click();
  await clearPromise;
  assert.equal(apiCalls.filter(c => c.url === '/api/teleop/clear_errors').length, 0);
  assert.equal(document.body.classList.contains('hc-dialog-open'), false);

  // Trigger restart_control and confirm -> POST /api/control/restart fires
  const restartPromise = vm.runInContext(`executeBlockerAction('restart_control')`, ctx);
  await new Promise(r => setImmediate(r));
  assert.ok(document.getElementById('hcSafeConfirmDialog'));
  assert.equal(wasNativeConfirmCalled(), false);
  document.getElementById('hcSafeConfirmOk').click();
  await restartPromise;
  assert.equal(apiCalls.filter(c => c.url === '/api/control/restart').length, 1);
});

test('socket.onclose immediately invalidates safety button freshness to fail-safe unknown state', async () => {
  const harness = createAppHarness();
  const { document, ctx, sockets } = harness;

  vm.runInContext(`
    connectWebSocket();
    renderSafetyButton({
      state: 'running',
      command_mux: { output_enabled: false },
    });
  `, ctx);
  const stopBtn = document.getElementById('stopButton');
  assert.equal(stopBtn.className, 'primary', 'should be in resume mode before disconnect');
  assert.equal(stopBtn.textContent, '解除急停');

  // Disconnect WS -> must immediately revert to fail-safe stop mode and zero freshness timestamp
  sockets[0].onclose();
  assert.equal(stopBtn.className, 'danger', 'disconnect must revert #stopButton to fail-safe danger state');
  assert.equal(stopBtn.textContent, '急停状态未知');
  const receivedAt = vm.runInContext('safetyStatusReceivedAt', ctx);
  assert.equal(receivedAt, 0, 'disconnect must clear safetyStatusReceivedAt');
});
