const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {JSDOM} = require('jsdom');
const {createAlertCenter, watchBadge} = require('../middleware/core/static/diagnostic_logs.js');

const response = body => ({ok: true, json: async () => body});
const settle = () => new Promise(resolve => setImmediate(resolve));

function createMockTimers() {
  let nextId = 1;
  const tasks = new Map();
  return {
    tasks,
    setTimeout(fn, ms) { const id = nextId++; tasks.set(id, {fn, ms}); return id; },
    clearTimeout(id) { tasks.delete(id); },
    fireAll() {
      for (const [id, task] of Array.from(tasks.entries())) {
        tasks.delete(id);
        task.fn();
      }
    },
  };
}

test('alert center deduplicates blockers, keeps blocked sticky, auto-dismisses warnings, and pauses on hover', () => {
  const dom = new JSDOM('<div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const timers = createMockTimers();
  const stack = dom.window.document.getElementById('alertPopupStack');
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    warnAutoDismissMs: 5000,
  });

  const blockers = {
    state: 'blocked',
    updated_at: 1798098798,
    items: [
      {code: 'qos_mismatch', severity: 'blocked', subsystem: 'ros', title: 'DDS QoS 协议不匹配', detail: '/observation/joint_states 不兼容'},
      {code: 'safety_stop_active', severity: 'warning', subsystem: 'control', title: '安全急停锁定中', detail: '等待恢复'},
      {code: 'hardware_readonly_groups', severity: 'info', subsystem: 'hardware', title: '只读模式', detail: '腰部未开启'},
    ],
  };

  center.syncBlockers(blockers);
  assert.equal(center.size(), 2);
  assert.equal(stack.querySelectorAll('.alert-popup.blocked').length, 1);
  assert.equal(stack.querySelectorAll('.alert-popup.warning').length, 1);
  assert.equal(timers.tasks.size, 1);

  // Repeated identical sync does not duplicate or schedule extra timers.
  center.syncBlockers(blockers);
  assert.equal(center.size(), 2);
  assert.equal(timers.tasks.size, 1);

  // Hovering warning card pauses auto-dismiss; leaving reschedules it.
  const warnCard = stack.querySelector('.alert-popup.warning');
  warnCard.dispatchEvent(new dom.window.Event('mouseenter'));
  assert.equal(timers.tasks.size, 0);
  warnCard.dispatchEvent(new dom.window.Event('mouseleave'));
  assert.equal(timers.tasks.size, 1);

  // Auto-dismiss removes warning only; blocked stays sticky.
  timers.fireAll();
  assert.equal(center.size(), 1);
  assert.equal(stack.querySelectorAll('.alert-popup.blocked').length, 1);

  // Dismissing blocked hides it while it stays active, then clearing + recurring re-shows it.
  stack.querySelector('.alert-popup.blocked .alert-popup-close').click();
  assert.equal(center.size(), 0);
  center.syncBlockers(blockers);
  assert.equal(center.size(), 0);
  center.syncBlockers({state: 'ready', items: []});
  center.syncBlockers(blockers);
  assert.equal(center.size(), 2);

  // Clearing removes resolved blocker popups automatically.
  center.syncBlockers({state: 'ready', items: []});
  assert.equal(center.size(), 0);

  center.dispose();
  dom.window.close();
});

test('watchBadge ignores baseline history, pops up new translated errors, and replaces redundant subsystem warning', async () => {
  const dom = new JSDOM('<a data-page="logs"></a><div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const navLink = doc.querySelector('a');
  const stack = doc.getElementById('alertPopupStack');
  const timers = createMockTimers();
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
  });

  const oldErr = {
    id: 10, level: 'error', source: 'vr_gateway', subsystem: 'middleware',
    kind: 'vr_input_fault', time: '2026-12-24T07:00:00.000Z', message: 'head tracking invalid',
  };
  const newErr = {
    id: 11, level: 'error', source: 'vr_gateway', subsystem: 'middleware',
    kind: 'vr_input_fault', time: '2026-12-24T07:01:00.000Z', message: 'no VR pose data for 645 ms',
  };

  let phase = 1;
  const pollPayload = () => phase === 1
    ? {session_id: 's1', summary: [{subsystem: 'middleware', recent_errors: 0, latest_error: oldErr}]}
    : {session_id: 's1', summary: [{subsystem: 'middleware', recent_errors: 1, latest_error: newErr}]};

  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    watcher = watchBadge(navLink, {fetch: () => Promise.resolve(response(pollPayload())), alertCenter: center, interval: 5000});
    await settle();
    assert.equal(center.size(), 0);

    // Seed redundant warning blocker for same subsystem; new error should replace it.
    center.syncBlockers({
      state: 'warning',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'middleware', title: 'middleware 子系统近期有 1 条错误', detail: 'no VR pose data'}],
    });
    assert.equal(center.size(), 1);

    phase = 2;
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1);
    const card = stack.querySelector('.alert-popup.error');
    assert.ok(card);
    assert.match(card.querySelector('.alert-popup-title').textContent, /VR 位姿数据断流/);

    // Subsequent identical blocker sync must not add back a redundant warning popup.
    center.syncBlockers({
      state: 'warning',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'middleware', title: 'middleware 子系统近期有 1 条错误', detail: 'no VR pose data'}],
    });
    assert.equal(center.size(), 1);

    // Clicking "查看运行日志" routes to #logs and closes popup.
    card.querySelector('.alert-popup-actions button').click();
    assert.equal(dom.window.location.hash, '#logs');
    assert.equal(center.size(), 0);
  } finally {
    if (watcher) watcher.dispose();
    center.dispose();
    global.setTimeout = origSetTimeout;
    global.clearTimeout = origClearTimeout;
    dom.window.close();
  }
});

test('modules/telemetry.js wires global blocker banner and compact camera summary toggle', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const appUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/telemetry.js');
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevAlerts = global.TeleopAlerts;
  const synced = [];
  global.document = doc;
  global.window = dom.window;
  global.TeleopAlerts = {syncBlockers: b => synced.push(b)};
  try {
    const telemetry = await import(appUrl);
    telemetry.renderStatus({
      active_blockers: {
        state: 'blocked',
        headline: 'DDS QoS 协议不匹配',
        items: [{code: 'qos_mismatch', severity: 'blocked', subsystem: 'ros', title: 'DDS QoS 协议不匹配', detail: '/observation/joint_states'}],
      },
      ros: {
        state: 'running',
        domain_id: 13,
        command_mux: {source: 'vr', output_enabled: true},
        topic_health: {},
      },
      vr: {state: 'running', protocol_version: 2, received: 120, tracking: {head: true, left: false, right: false}},
      camera: {
        state: 'running',
        capture_fps: 30,
        fps_window_seconds: 2,
        webrtc_output_fps: 30,
        webrtc_feedback_received: true,
        webrtc_fraction_lost_pct: 0,
        webrtc_rtt_ms: 6.2,
        webrtc_bitrate_mbps: 0.95,
        webrtc_encode_ms: 2.5,
      },
      websocket_clients: 2,
    });
    const banner = doc.getElementById('globalBlockerBanner');
    assert.equal(banner.hidden, false);
    assert.match(banner.className, /blocked/);
    assert.equal(doc.getElementById('globalBlockerBadge').textContent, '阻塞');
    assert.match(doc.getElementById('globalBlockerDetails').textContent, /DDS QoS 协议不匹配/);
    assert.equal(synced.length, 1);

    const meta = doc.getElementById('cameraMeta');
    const detail = doc.getElementById('cameraMetaDetail');
    const toggle = doc.getElementById('cameraMetaToggle');
    assert.ok(meta.textContent.length < detail.textContent.length);
    assert.match(meta.textContent, /30\.0 FPS/);
    assert.match(meta.textContent, /RTT 6\.2 ms/);
    assert.equal(toggle.hidden, false);
    assert.equal(detail.hidden, true);
    toggle.click();
    assert.equal(detail.hidden, false);
    assert.equal(toggle.textContent, '收起');
  } finally {
    global.document = prevDoc;
    global.window = prevWin;
    global.TeleopAlerts = prevAlerts;
    dom.window.close();
  }
});
