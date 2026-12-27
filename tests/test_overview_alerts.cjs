const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {JSDOM} = require('jsdom');
const {createAlertCenter, mount, watchBadge} = require('../middleware/core/static/diagnostic_logs.js');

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
  const newWarn = {
    id: 12, source: 'hardware/upper_body',
    kind: 'control_clip', time: '2026-12-24T07:02:00.000Z', message: 'velocity clipped',
  };
  const clearedWarn = {
    id: 5, source: 'control/v23_solver',
    kind: 'control_clip', time: '2026-12-24T07:02:00.000Z', message: 'old cleared warning',
  };

  let phase = 1;
  const pollPayload = () => phase === 1
    ? {session_id: 's1', summary: [
        {subsystem: 'middleware', recent_errors: 0, latest_error: oldErr},
        {subsystem: 'control', recent_errors: 0, latest_warning: {id: 2, source: 'control/v23_solver', message: 'init'}},
      ]}
    : {session_id: 's1', summary: [
        {subsystem: 'middleware', recent_errors: 1, latest_error: newErr},
        {subsystem: 'hardware', recent_errors: 0, latest_warning: newWarn},
        {subsystem: 'control', recent_errors: 0, latest_warning: clearedWarn},
      ]};

  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    dom.window.localStorage.setItem('hc_diag_cleared_v1:s1', JSON.stringify({allBeforeId: 0, bySubsystem: {control: 8}}));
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
    assert.equal(center.size(), 2);
    const card = stack.querySelector('.alert-popup.error');
    assert.ok(card);
    assert.match(card.querySelector('.alert-popup-title').textContent, /VR 位姿数据断流/);
    const warnCards = stack.querySelectorAll('.alert-popup.warning');
    assert.equal(warnCards.length, 1);
    assert.match(warnCards[0].textContent, /速度限幅已截断/);

    // Subsequent identical blocker sync must not add back a redundant warning popup.
    center.syncBlockers({
      state: 'warning',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'middleware', title: 'middleware 子系统近期有 1 条错误', detail: 'no VR pose data'}],
    });
    assert.equal(center.size(), 2);

    // Clicking "查看运行日志" routes to #logs and closes popup.
    card.querySelector('.alert-popup-actions button').click();
    assert.equal(dom.window.location.hash, '#logs');
    assert.equal(center.size(), 1);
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

test('alert center renders blocker action buttons and invokes action handler', () => {
  const dom = new JSDOM('<div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const timers = createMockTimers();
  const stack = dom.window.document.getElementById('alertPopupStack');
  const invoked = [];
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    onAction: (actionId, ctx) => invoked.push({actionId, ctx}),
  });
  center.syncBlockers({
    state: 'blocked',
    updated_at: 1798098798,
    items: [{
      code: 'arm_driver_fault',
      severity: 'blocked',
      subsystem: 'hardware',
      title: '机械臂驱动报错',
      detail: '右臂故障',
      actions: [
        {id: 'clear_arms', label: '机械臂清错', primary: true},
        {id: 'open_logs', label: '查看日志'},
      ],
    }],
  });
  const btns = stack.querySelectorAll('.alert-popup-actions button');
  assert.equal(btns.length, 2);
  assert.equal(btns[0].textContent, '机械臂清错');
  btns[0].click();
  assert.equal(invoked.length, 1);
  assert.equal(invoked[0].actionId, 'clear_arms');
  assert.equal(invoked[0].ctx.subsystem, 'hardware');
  btns[1].click();
  assert.equal(dom.window.location.hash, '#logs');
  assert.equal(center.size(), 0);
  center.dispose();
  dom.window.close();
});

test('telemetry humanizes intervention errors and exposes blocker action buttons on banner', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const appUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/telemetry.js');
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevAlerts = global.TeleopAlerts;
  const synced = [];
  let handlerSet = null;
  global.document = doc;
  global.window = dom.window;
  global.TeleopAlerts = {
    syncBlockers: b => synced.push(b),
    setActionHandler: fn => { handlerSet = fn; },
  };
  try {
    const telemetry = await import(appUrl);
    telemetry.renderStatus({
      safety_stop_active: true,
      active_blockers: {
        state: 'blocked',
        headline: '模型控制或接管已暂停锁定',
        items: [{
          code: 'intervention_fault',
          severity: 'blocked',
          subsystem: 'control',
          title: '模型控制或接管已暂停锁定',
          detail: 'timeout',
          actions: [
            {id: 'recover_intervention', label: '故障复位', primary: true},
            {id: 'reset_inference', label: '重置推理会话'},
          ],
        }],
      },
      ros: {state: 'running', domain_id: 13, command_mux: {source: 'vr', output_enabled: false}, topic_health: {}},
      vr: {state: 'running', tracking: {}},
      camera: {state: 'disabled'},
    });
    assert.equal(typeof handlerSet, 'function');
    const actionBtns = doc.querySelectorAll('#globalBlockerActions button[data-action-id]');
    assert.equal(actionBtns.length, 2);
    assert.equal(actionBtns[0].dataset.actionId, 'recover_intervention');
    assert.equal(actionBtns[1].dataset.actionId, 'reset_inference');
    assert.match(telemetry.humanizeInterventionError('feedback or control participants are not ready'), /解除急停/);
    assert.ok(doc.getElementById('resetSafetyTuningDefaults'));
    assert.ok(doc.querySelector('[data-path="ros.intervention.peer_heartbeat_timeout_sec"]'));
    assert.ok(doc.querySelector('[data-path="ros.command_mux.hardware_ready_timeout_sec"]'));
    assert.ok(doc.getElementById('interventionResetInference'));

    telemetry.renderStatus({
      performance: {
        psi: {available: true, cpu_some_avg10: 6.4, memory_some_avg10: 0.2, io_some_avg10: 1.5},
        cpu: {sampled: true, core_count: 12, avg_pct: 28.5, peak_core: 9, peak_pct: 91.0, peak_iowait_pct: 2.0},
        control: {samples: 120, last_ms: 1.25, max_ms: 4.8, slow_count: 0, recent_slow_count: 0, contention_count: 0, recent_contention_count: 0},
        callbacks: {max_ms: 3.4, slow_count: 0, recent_slow_count: 0, latest_slow_name: '', latest_slow_ms: 0},
        media: {active: true, backend: 'x264', encode_ms: 36.2, send_p99_ms: 58.4, overwritten: 2, skipped: 5},
        recording: {active: true, queue_pct: 18.0, dropped: 0, export_state: ''},
        bottleneck: {state: 'bottleneck', source: 'encode', label: '视频编码瓶颈', headline: '相机编码耗时 36.2 ms'},
      },
      ros: {state: 'running', domain_id: 13, command_mux: {source: 'vr', output_enabled: false}, topic_health: {}},
      vr: {state: 'running', tracking: {}},
      camera: {state: 'running'},
    });
    assert.equal(doc.getElementById('perfBottleneckBadge').textContent, '视频编码瓶颈');
    assert.match(doc.getElementById('perfBottleneckBadge').className, /bad/);
    assert.match(doc.getElementById('perfCpuPeak').textContent, /CPU 9 · 91\.0%/);
    assert.equal(doc.getElementById('perfControlMs').textContent, '1.25 ms');
    assert.match(doc.getElementById('perfEncodeMs').textContent, /36\.2 \/ 58\.4 ms/);
    assert.match(doc.getElementById('perfCellEncode').className, /culprit-bad/);
    assert.doesNotMatch(doc.getElementById('perfCellControl').className, /culprit/);
  } finally {
    global.document = prevDoc;
    global.window = prevWin;
    global.TeleopAlerts = prevAlerts;
    dom.window.close();
  }
});

test('resetSafetyTuningDefaults restores active profile defaults instead of generic 0.25 rad/s fallback', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#config'});
  const doc = dom.window.document;
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevLoc = global.location;
  const prevStorage = global.localStorage;
  const prevFetch = global.fetch;
  const prevWS = global.WebSocket;
  const prevSetInterval = global.setInterval;
  const intervals = [];
  global.document = doc;
  global.window = dom.window;
  global.location = dom.window.location;
  global.localStorage = dom.window.localStorage;
  global.setInterval = (fn, ms) => { const id = prevSetInterval(fn, ms); intervals.push(id); return id; };
  global.WebSocket = class {
    constructor() { this.readyState = 1; }
    send() {}
    close() {}
  };
  const defaultsUrls = [];
  global.fetch = async (url) => {
    if (String(url).startsWith('/api/config/defaults')) {
      defaultsUrls.push(String(url));
      return response({
        profile_id: 'x1',
        defaults: {
          'safety.enabled': true,
          'safety.stop_on_startup': true,
          'vr.web_pose_hz': 10,
          'ros.command_mux.source': 'vr',
          'ros.command_mux.hardware_ready_timeout_sec': 2.0,
          'ros.intervention.legacy_topics': true,
          'ros.intervention.automatic_recording': false,
          'ros.intervention.first_point_jump_rad': 0.5,
          'ros.intervention.max_target_error_rad': 0.3,
          'ros.intervention.max_arm_velocity_rad_s': 2.0,
          'ros.intervention.max_arm_acceleration_rad_s2': 3.0,
          'ros.intervention.peer_heartbeat_timeout_sec': 1.0,
        },
      });
    }
    if (url === '/api/config') {
      return response({
        server: {host: '0.0.0.0', port: 7876},
        robot_profiles: {root: '../adapters/robots', active: 'x1'},
        simulation: {headless: true, with_control: true, debug_joints: false},
        safety: {enabled: false, stop_on_startup: false},
        vr: {enabled: true, pose_port: 5005, hand_port: 5008, discovery_port: 5006, outbound_host: '', outbound_port: 5007, pose_timeout_ms: 600, web_pose_hz: 25},
        camera: {enabled: false, encoder_backend: 'x264', fec: {enabled: false}, streams: []},
        ros: {
          domain_id: 13,
          node_name: 'hc_teleop_middleware',
          command_mux: {source: 'motion', hardware_ready_timeout_sec: 0.2},
          intervention: {
            legacy_topics: false,
            automatic_recording: true,
            first_point_jump_rad: 0.9,
            max_target_error_rad: 0.8,
            max_arm_velocity_rad_s: 0.1,
            max_arm_acceleration_rad_s2: 1.0,
            peer_heartbeat_timeout_sec: 3.5,
          },
          recording: {directory: 'runtime/topic_recordings', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
          subscriptions: [],
        },
      });
    }
    if (url === '/api/robot-profiles') {
      return response({active: 'x1', profiles: [{id: 'x1', display_name: 'X1'}, {id: 'x1l', display_name: 'X1L'}], standard_topics: {}});
    }
    return response({state: 'stopped', logs: []});
  };
  try {
    const mainUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/main.js');
    const mainMod = await import(mainUrl);
    await mainMod.init();
    assert.equal(doc.querySelector('[data-path="ros.intervention.legacy_topics"]').checked, false);
    assert.equal(doc.querySelector('[data-path="ros.intervention.max_arm_velocity_rad_s"]').value, '0.1');

    doc.getElementById('resetSafetyTuningDefaults').click();
    await settle();
    await settle();

    assert.equal(doc.querySelector('[data-path="ros.intervention.legacy_topics"]').checked, true);
    assert.equal(doc.querySelector('[data-path="ros.intervention.automatic_recording"]').checked, false);
    assert.equal(doc.querySelector('[data-path="ros.intervention.max_arm_velocity_rad_s"]').value, '2');
    assert.equal(doc.querySelector('[data-path="ros.command_mux.hardware_ready_timeout_sec"]').value, '2');
    assert.ok(defaultsUrls.some(u => u.includes('profile=x1')));

    // Even when user changes #robotProfileSelect dropdown without activating it,
    // resetSafetyTuningDefaults still fetches the ACTIVE profile ('x1'), not 'x1l'.
    defaultsUrls.length = 0;
    const sel = doc.getElementById('robotProfileSelect');
    sel.value = 'x1l';
    doc.getElementById('resetSafetyTuningDefaults').click();
    await settle();
    await settle();
    assert.deepEqual(defaultsUrls, ['/api/config/defaults?profile=x1']);

    // Clearing a numeric field must raise a clear validation error instead of silently coercing "" to 0.
    const cfgUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/config.js');
    const cfgMod = await import(cfgUrl);
    const domainInput = doc.querySelector('[data-path="ros.domain_id"]');
    domainInput.value = '';
    assert.throws(() => cfgMod.collectConfig(), /数值配置项.*不能为空/);
    domainInput.value = '0';
    assert.equal(cfgMod.collectConfig().ros.domain_id, 0);

    // Failed source switch + failed status refresh must revert optimistic .active state.
    const vrBtn = doc.getElementById('sourceVr');
    const motionBtn = doc.getElementById('sourceMotion');
    vrBtn.classList.add('active');
    motionBtn.classList.remove('active');
    const savedFetch = global.fetch;
    global.fetch = async (url) => {
      if (url === '/api/teleop/source') {
        return {ok: false, status: 500, text: async () => 'disk full', json: async () => ({error: 'disk full'})};
      }
      if (url === '/api/status') {
        throw new Error('network down');
      }
      return savedFetch(url);
    };
    motionBtn.click();
    await settle();
    await settle();
    assert.equal(vrBtn.classList.contains('active'), true);
    assert.equal(motionBtn.classList.contains('active'), false);
    global.fetch = savedFetch;
  } finally {
    for (const id of intervals) clearInterval(id);
    global.setInterval = prevSetInterval;
    global.document = prevDoc;
    global.window = prevWin;
    global.location = prevLoc;
    global.localStorage = prevStorage;
    global.fetch = prevFetch;
    global.WebSocket = prevWS;
    dom.window.close();
  }
});

test('alert center does not flicker or evict sticky blocked cards when 4+ blocked items are active', () => {
  const dom = new JSDOM('<div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const timers = createMockTimers();
  const stack = dom.window.document.getElementById('alertPopupStack');
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    maxVisible: 3,
  });

  const makeBlockers = () => ({
    state: 'blocked',
    updated_at: 1798098798,
    items: [
      {code: 'b1', severity: 'blocked', subsystem: 'ros', title: 'Blocked 1', detail: 'd1'},
      {code: 'b2', severity: 'blocked', subsystem: 'hardware', title: 'Blocked 2', detail: 'd2'},
      {code: 'b3', severity: 'blocked', subsystem: 'control', title: 'Blocked 3', detail: 'd3'},
      {code: 'b4', severity: 'blocked', subsystem: 'middleware', title: 'Blocked 4', detail: 'd4'},
    ],
  });

  center.syncBlockers(makeBlockers());
  const firstIds = Array.from(stack.querySelectorAll('.alert-popup')).map(el => el.dataset.alertId);
  assert.equal(firstIds.length, 3);
  assert.deepEqual(firstIds, ['blocker:b3:control', 'blocker:b2:hardware', 'blocker:b1:ros']);

  // Repeated polling must keep the exact same 3 sticky cards instead of cycling/flickering.
  center.syncBlockers(makeBlockers());
  center.syncBlockers(makeBlockers());
  const stableIds = Array.from(stack.querySelectorAll('.alert-popup')).map(el => el.dataset.alertId);
  assert.deepEqual(stableIds, firstIds);

  // Dismissing one sticky card promotes the 4th blocked item cleanly on next sync.
  stack.querySelector('[data-alert-id="blocker:b1:ros"] .alert-popup-close').click();
  center.syncBlockers(makeBlockers());
  const afterDismissIds = Array.from(stack.querySelectorAll('.alert-popup')).map(el => el.dataset.alertId);
  assert.equal(afterDismissIds.length, 3);
  assert.ok(afterDismissIds.includes('blocker:b4:middleware'));
  assert.ok(!afterDismissIds.includes('blocker:b1:ros'));

  center.dispose();
  dom.window.close();
});

test('renderGlobalBlockers preserves identical DOM nodes across 1s ticks and shared lock blocks concurrent mutations', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const telemetryUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/telemetry.js') + '?audit=1';
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevFetch = global.fetch;
  const prevCrypto = global.crypto;
  const prevAlerts = global.TeleopAlerts;
  const calls = [];
  let releaseSecond = null;

  global.document = doc;
  global.window = dom.window;
  global.TeleopAlerts = {syncBlockers: () => {}, setActionHandler: () => {}};
  global.crypto = {getRandomValues: (arr) => { arr.fill(7); return arr; }};
  global.fetch = async (url, opts) => {
    calls.push({url, body: opts && opts.body ? JSON.parse(opts.body) : null});
    if (url === '/api/control/ownership') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({session_id: 'sess-2', epoch: 9, state: 'FAULT'})};
    }
    if (url === '/api/control/intervention/recover') {
      return {ok: false, status: 409, text: async () => 'stale session or epoch', json: async () => ({error: 'stale session or epoch'})};
    }
    if (url === '/api/safety/resume') {
      await new Promise((resolve) => { releaseSecond = resolve; });
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({ok: true})};
    }
    return {ok: true, status: 200, text: async () => '{}', json: async () => ({})};
  };

  try {
    const telemetry = await import(telemetryUrl);
    const blockers = {
      state: 'blocked',
      headline: '需要复位',
      items: [{
        code: 'safety_stop_active',
        severity: 'blocked',
        subsystem: 'control',
        title: '安全急停锁定中',
        detail: '等待确认',
        actions: [{id: 'resume_safety', label: '解除急停', primary: true}],
      }],
    };
    telemetry.renderGlobalBlockers(blockers);
    const btnBefore = doc.querySelector('#globalBlockerActions button[data-action-id="resume_safety"]');
    const rowBefore = doc.querySelector('#globalBlockerDetails .global-blocker-item');
    telemetry.renderGlobalBlockers(blockers);
    const btnAfter = doc.querySelector('#globalBlockerActions button[data-action-id="resume_safety"]');
    const rowAfter = doc.querySelector('#globalBlockerDetails .global-blocker-item');
    assert.equal(btnBefore, btnAfter);
    assert.equal(rowBefore, rowAfter);

    // Triggering blocker action acquires shared lock and prevents concurrent intervention action.
    const pendingResume = telemetry.executeBlockerAction('resume_safety');
    assert.equal(btnAfter.disabled, true);
    await telemetry.executeBlockerAction('reset_inference');
    assert.equal(calls.filter(c => c.url === '/api/control/inference/reset').length, 0);
    if (releaseSecond) releaseSecond();
    await pendingResume;
    assert.equal(btnAfter.disabled, false);

    // Stale session or epoch must NOT silently retry recover against a new epoch.
    telemetry.renderIntervention({session_id: 'sess-1', epoch: 1, state: 'FAULT', dagger_enabled: false, peers: {motion: true, teleop: true}}, {});
    await telemetry.executeBlockerAction('recover_intervention');
    assert.equal(calls.filter(c => c.url === '/api/control/intervention/recover').length, 1);
    assert.ok(calls.some(c => c.url === '/api/control/ownership'));
  } finally {
    global.document = prevDoc;
    global.window = prevWin;
    global.fetch = prevFetch;
    global.crypto = prevCrypto;
    global.TeleopAlerts = prevAlerts;
    dom.window.close();
  }
});

test('alert center keeps unseen errors when sticky-full and suppresses paired blocker after log dismiss', async () => {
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
    maxVisible: 3,
  });

  // Fill all 3 slots with sticky blocked cards.
  center.syncBlockers({
    state: 'blocked',
    items: [
      {code: 'b1', severity: 'blocked', subsystem: 'ros', title: 'B1', detail: 'd1'},
      {code: 'b2', severity: 'blocked', subsystem: 'hardware', title: 'B2', detail: 'd2'},
      {code: 'b3', severity: 'blocked', subsystem: 'control', title: 'B3', detail: 'd3'},
    ],
  });
  assert.equal(center.size(), 3);

  let phase = 1;
  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    watcher = watchBadge(navLink, {
      fetch: () => Promise.resolve(response(phase === 1
        ? {session_id: 's1', summary: [{subsystem: 'middleware', recent_errors: 0, latest_error: {id: 1, message: 'old'}}]}
        : {session_id: 's1', summary: [{subsystem: 'middleware', recent_errors: 1, latest_error: {id: 2, level: 'error', source: 'middleware', message: 'unseen critical fault'}}]}
      )),
      alertCenter: center,
      interval: 5000,
    });
    await settle();
    phase = 2;
    timers.fireAll();
    await settle();
    // Capacity full -> not yet displayed, must NOT be permanently dropped.
    assert.equal(center.size(), 3);
    // Free one slot and poll again -> unseen error surfaces.
    stack.querySelector('[data-alert-id="blocker:b1:ros"] .alert-popup-close').click();
    timers.fireAll();
    await settle();
    const errCard = Array.from(stack.querySelectorAll('.alert-popup.error'))[0];
    assert.ok(errCard);
    assert.match(errCard.textContent, /unseen critical fault/);

    // Dismissing the log error popup suppresses immediate paired blocker re-pop.
    errCard.querySelector('.alert-popup-close').click();
    center.syncBlockers({
      state: 'warning',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'middleware', title: 'middleware 子系统近期有 1 条错误', detail: 'unseen critical fault'}],
    });
    assert.equal(stack.querySelectorAll('[data-alert-id="blocker:recent_subsystem_error:middleware"]').length, 0);
  } finally {
    if (watcher) watcher.dispose();
    center.dispose();
    global.setTimeout = origSetTimeout;
    global.clearTimeout = origClearTimeout;
    dom.window.close();
  }
});

test('round2: dismissing translated Chinese log error suppresses raw English recent_subsystem_error, sticky-full preserves suppression, and session change clears alertCenter', async () => {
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
    maxVisible: 3,
  });

  // 1. Push a log error whose message hits explainEntry -> Chinese detail hint.
  const shown = center.pushLogEntry({
    id: 11,
    level: 'error',
    source: 'vr_gateway',
    subsystem: 'vr',
    kind: 'vr_input_fault',
    time: '2026-12-25T08:00:00.000Z',
    message: '[vr] [ERROR] no VR pose data for 645 ms',
  });
  assert.equal(shown, true);
  const vrCard = stack.querySelector('.alert-popup.error');
  assert.ok(vrCard);
  assert.match(vrCard.textContent, /未收到头显位姿包/);

  // Dismissing the Chinese log card must suppress raw English recent_subsystem_error (both with and without latest_error_id).
  vrCard.querySelector('.alert-popup-close').click();
  assert.equal(center.size(), 0);
  center.syncBlockers({
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'vr',
      title: 'vr 子系统近期有 1 条错误',
      detail: '[vr] [ERROR] no VR pose data for 645 ms',
      latest_error_id: 11,
    }],
  });
  assert.equal(center.size(), 0);
  center.syncBlockers({
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'vr',
      title: 'vr 子系统近期有 1 条错误',
      detail: '[vr] [ERROR] no VR pose data for 645 ms',
    }],
  });
  assert.equal(center.size(), 0);

  // 2. Fill all 3 slots with sticky blocked cards; pushing a new log error fails due to capacity
  // and must NOT prematurely clear dismissedSubsystems for id 11.
  center.syncBlockers({
    state: 'blocked',
    items: [
      {code: 'b1', severity: 'blocked', subsystem: 'ros', title: 'B1', detail: 'd1'},
      {code: 'b2', severity: 'blocked', subsystem: 'hardware', title: 'B2', detail: 'd2'},
      {code: 'b3', severity: 'blocked', subsystem: 'control', title: 'B3', detail: 'd3'},
    ],
  });
  assert.equal(center.size(), 3);
  const rejected = center.pushLogEntry({
    id: 12,
    level: 'error',
    source: 'vr_gateway',
    subsystem: 'vr',
    message: '[vr] [ERROR] no VR pose data for 980 ms',
  });
  assert.equal(rejected, false);

  // Freeing blocked cards and syncing error id 11 again still keeps id 11 suppressed,
  // while syncing newer latest_error_id: 12 surfaces the new blocker.
  center.syncBlockers({
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'vr',
      title: 'vr 子系统近期有 1 条错误',
      detail: '[vr] [ERROR] no VR pose data for 645 ms',
      latest_error_id: 11,
    }],
  });
  assert.equal(center.size(), 0);
  center.syncBlockers({
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'vr',
      title: 'vr 子系统近期有 2 条错误',
      detail: '[vr] [ERROR] no VR pose data for 980 ms',
      latest_error_id: 12,
    }],
  });
  assert.equal(center.size(), 1);

  // 3. Session ID change in watchBadge clears dismissedKeys and dismissedSubsystems across restarts.
  stack.querySelector('.alert-popup-close').click();
  center.pushLogEntry({
    id: 2,
    level: 'error',
    source: 'middleware',
    subsystem: 'middleware',
    message: 'restartable fault',
  });
  stack.querySelector('.alert-popup-close').click();
  assert.equal(center.size(), 0);

  let pollStep = 0;
  const payloads = [
    {session_id: 'sess-old', summary: [{subsystem: 'middleware', recent_errors: 1, latest_error: {id: 2, message: 'restartable fault'}}]},
    {session_id: 'sess-new', summary: [{subsystem: 'middleware', recent_errors: 0, latest_error: null}]},
    {session_id: 'sess-new', summary: [{subsystem: 'middleware', recent_errors: 1, latest_error: {id: 2, level: 'error', source: 'middleware', message: 'restartable fault'}}]},
  ];
  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    watcher = watchBadge(navLink, {
      fetch: () => Promise.resolve(response(payloads[Math.min(pollStep++, payloads.length - 1)])),
      alertCenter: center,
      interval: 5000,
    });
    await settle();
    timers.fireAll();
    await settle();
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1);
    assert.match(stack.textContent, /restartable fault/);
  } finally {
    if (watcher) watcher.dispose();
    center.dispose();
    global.setTimeout = origSetTimeout;
    global.clearTimeout = origClearTimeout;
    dom.window.close();
  }
});

test('round2: emergency stop bypasses busy lock while resume stays gated, buttons resync after WS tick & confirm cancel, api reads message, and collectConfig is atomic', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const timers = createMockTimers();
  const stack = doc.getElementById('alertPopupStack');
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
  });

  const baseDir = path.join(__dirname, '../middleware/core/static/modules');
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevFetch = global.fetch;
  const prevCrypto = global.crypto;
  const prevAlerts = global.TeleopAlerts;
  const prevBusy = global.TeleopIsControlBusy;
  const calls = [];
  let releaseRestart = null;
  let currentOutputEnabled = true;

  const makeStatus = () => ({
    safety_stop_active: !currentOutputEnabled,
    ros: {
      state: 'running',
      domain_id: 79,
      subscriptions: [],
      messages: 10,
      command_mux: {source: 'vr', output_enabled: currentOutputEnabled},
      ownership: {session_id: 's1', epoch: 1, state: 'OFF', dagger_enabled: false, peers: {motion: true, teleop: true}},
    },
    active_blockers: {
      state: 'blocked',
      headline: '控制需要处理',
      items: [{
        code: 'control_process_unhealthy',
        severity: 'blocked',
        subsystem: 'control',
        title: '控制进程异常',
        detail: '等待重启',
        actions: [
          {id: 'restart_control', label: '重启控制进程', primary: true},
          {id: 'open_logs', label: '查看日志'},
        ],
      }],
    },
    performance: {
      bottleneck: {state: 'warning', source: 'disk_io', label: '写盘告警', headline: '近期发生录制丢帧'},
      psi: {available: true, io_some_avg10: 5.0},
      cpu: {sampled: true, core_count: 12, avg_pct: 20, peak_core: 8, peak_pct: 55, peak_iowait_pct: 2.5},
      control: {samples: 10, last_ms: 1.2, max_ms: 3.4, slow_count: 0, contention_count: 0},
      callbacks: {max_ms: 2.0, slow_count: 0},
      media: {active: false},
      recording: {queue_pct: 40, dropped: 12, recent_dropped: 3},
      tones: {disk_io: 'bad'},
    },
  });

  global.document = doc;
  global.window = dom.window;
  global.TeleopAlerts = center;
  global.crypto = {getRandomValues: (arr) => { arr.fill(3); return arr; }};
  global.fetch = async (url, opts) => {
    calls.push({url, method: (opts && opts.method) || 'GET'});
    if (url === '/api/control/restart') {
      await new Promise((resolve) => { releaseRestart = resolve; });
      return {ok: true, status: 200, text: async () => '{"ok":true}', json: async () => ({ok: true, message: 'restarted'})};
    }
    if (url === '/api/safety/stop') {
      currentOutputEnabled = false;
      return {ok: true, status: 200, text: async () => '{"stopped":true}', json: async () => ({stopped: true})};
    }
    if (url === '/api/safety/resume') {
      currentOutputEnabled = true;
      return {ok: true, status: 200, text: async () => '{"accepted":true}', json: async () => ({accepted: true})};
    }
    if (url === '/api/teleop/clear_errors') {
      const body = JSON.stringify({accepted: false, message: '请先旋出急停按钮后再清错'});
      return {ok: false, status: 409, text: async () => body, json: async () => JSON.parse(body)};
    }
    return {ok: true, status: 200, text: async () => JSON.stringify(makeStatus()), json: async () => makeStatus()};
  };

  try {
    const stateMod = await import('file://' + path.join(baseDir, 'state.js'));
    const apiMod = await import('file://' + path.join(baseDir, 'api.js'));
    const configMod = await import('file://' + path.join(baseDir, 'config.js'));
    const telemetry = await import('file://' + path.join(baseDir, 'telemetry.js'));

    // P2-4: api() extracts payload.message on 409 responses.
    await assert.rejects(
      () => apiMod.api('/api/teleop/clear_errors', {method: 'POST', body: '{}'}),
      /请先旋出急停按钮后再清错/,
    );

    // P3-6c: performance card displays 10s recent_dropped alongside cumulative dropped.
    telemetry.renderStatus(makeStatus());
    assert.match(doc.querySelector('#perfIoMeta').textContent, /近10s丢帧 3 \/ 累计 12/);

    // P2-3: Cancelling window.confirm leaves all buttons enabled and sends no request.
    dom.window.confirm = () => false;
    const beforeCancelCalls = calls.length;
    await telemetry.executeBlockerAction('clear_arms');
    assert.equal(calls.length, beforeCancelCalls);
    assert.equal(doc.querySelector('#sourceMotion').disabled, false);

    // Start slow restart_control action; simulate mid-flight WS status push.
    dom.window.confirm = () => true;
    const pendingRestart = telemetry.executeBlockerAction('restart_control');
    await settle();
    telemetry.renderStatus(makeStatus());

    const popupRestartBtn = stack.querySelector('button[data-action-id="restart_control"]');
    const popupLogsBtn = stack.querySelector('button[data-action-id="open_logs"]');
    const stopBtn = doc.querySelector('#stopButton');
    assert.equal(popupRestartBtn.disabled, true);
    assert.equal(popupLogsBtn.disabled, false);
    assert.equal(doc.querySelector('#sourceMotion').disabled, true);
    assert.equal(doc.querySelector('#interventionResetInference').disabled, true);

    // P1-1: #stopButton (emergency stop) MUST remain enabled and bypass busy lock!
    assert.equal(stopBtn.textContent, '急停');
    assert.equal(stopBtn.disabled, false);
    await telemetry.toggleSafety();
    assert.ok(calls.some(c => c.url === '/api/safety/stop'));

    // Now output_enabled === false ('解除急停'): resume MUST stay disabled while restart_control is still in flight.
    assert.equal(stopBtn.textContent, '解除急停');
    assert.equal(stopBtn.disabled, true);
    const resumeCallsBefore = calls.filter(c => c.url === '/api/safety/resume').length;
    await telemetry.toggleSafety();
    assert.equal(calls.filter(c => c.url === '/api/safety/resume').length, resumeCallsBefore);

    // P2-3: Once restart_control finishes, finally: immediately unlocks resume, source, intervention, and popup buttons.
    releaseRestart();
    await pendingRestart;
    assert.equal(stopBtn.disabled, false);
    assert.equal(doc.querySelector('#sourceMotion').disabled, false);
    assert.equal(doc.querySelector('#interventionResetInference').disabled, false);
    assert.equal(stack.querySelector('button[data-action-id="restart_control"]').disabled, false);

    // P3-6a: collectConfig() does not mutate state.config when validation fails mid-way.
    const initialCfg = {
      server: {port: 8080},
      vr: {listen_port: 9000},
      ros: {recording: {directory: 'runtime/orig', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'}},
      camera: {codec: 'H264', streams: []},
    };
    stateMod.setConfig(structuredClone(initialCfg));
    configMod.renderConfig();
    for (const numInput of doc.querySelectorAll('input[type="number"][data-path]')) {
      if (!String(numInput.value || '').trim()) numInput.value = '10';
    }
    const firstInput = doc.querySelector('input[data-path="server.port"]') || doc.querySelector('input[data-path]');
    assert.ok(firstInput);
    const firstPath = firstInput.dataset.path;
    const origVal = stateMod.getPath(stateMod.config, firstPath);
    firstInput.value = '9999';
    const fpsInput = doc.querySelector('#topicRecordingLerobotFps');
    fpsInput.value = '999'; // invalid (> 60) after [data-path] loop runs
    assert.throws(() => configMod.collectConfig(), /LeRobot 帧率/);
    assert.equal(stateMod.getPath(stateMod.config, firstPath), origVal);
    assert.equal(stateMod.config.ros.recording.lerobot_fps, 15);

    // Round-3 P2-4: collectConfig() even when valid does NOT prematurely mutate state.config before PUT /api/config succeeds.
    fpsInput.value = '20';
    const validDraft = configMod.collectConfig();
    assert.equal(stateMod.getPath(validDraft, firstPath), 9999);
    assert.equal(validDraft.ros.recording.lerobot_fps, 20);
    assert.equal(stateMod.getPath(stateMod.config, firstPath), origVal);
    assert.equal(stateMod.config.ros.recording.lerobot_fps, 15);
  } finally {
    center.dispose();
    global.document = prevDoc;
    global.window = prevWin;
    global.fetch = prevFetch;
    global.crypto = prevCrypto;
    global.TeleopAlerts = prevAlerts;
    global.TeleopIsControlBusy = prevBusy;
    dom.window.close();
  }
});

test('round3: failed PUT /api/config on #saveConfig, #saveCameras, and #saveRecording rolls back in-memory config state', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#config'});
  const doc = dom.window.document;
  const appCode = fs.readFileSync(path.join(__dirname, '../middleware/core/static/app.js'), 'utf8')
    .replace(/init\(\);\s*$/, '');
  const vm = require('node:vm');

  let rejectPut = true;
  const serverCfg = {
    server: {host: '0.0.0.0', port: 8080},
    vr: {listen_port: 9000, web_pose_hz: 30},
    safety: {enabled: true, stop_on_startup: true},
    robot_profiles: {active: 'x1', root: 'adapters/robots'},
    ros: {
      domain_id: 79,
      command_mux: {source: 'vr', hardware_ready_timeout_sec: 1.0},
      intervention: {
        legacy_topics: false,
        automatic_recording: true,
        first_point_jump_rad: 0.35,
        max_target_error_rad: 0.5,
        max_arm_velocity_rad_s: 1.0,
        max_arm_acceleration_rad_s2: 4.0,
        peer_heartbeat_timeout_sec: 1.0,
      },
      recording: {directory: 'runtime/orig', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
      subscriptions: [],
    },
    camera: {enabled: false, codec: 'H264', width: 640, height: 400, fps: 30, bitrate_mbps: 2, fec: {enabled: false}, streams: []},
    simulation: {headless: true, with_control: true},
  };

  let lastPutBody = null;
  const fetchMock = async (url, opts) => {
    const method = (opts && opts.method) || 'GET';
    if (url === '/api/auth/status') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({auth_required: false, authenticated: true})};
    }
    if (url === '/api/config' && method === 'GET') {
      return {ok: true, status: 200, text: async () => JSON.stringify(serverCfg), json: async () => structuredClone(serverCfg)};
    }
    if (url === '/api/config' && method === 'PUT') {
      lastPutBody = JSON.parse(opts.body);
      if (rejectPut) {
        const errBody = JSON.stringify({error: '正在录制中，禁止修改配置'});
        return {ok: false, status: 409, text: async () => errBody, json: async () => JSON.parse(errBody)};
      }
      return {
        ok: true,
        status: 200,
        text: async () => JSON.stringify({config: lastPutBody, control_runtime: {state: 'running'}}),
        json: async () => ({config: structuredClone(lastPutBody), control_runtime: {state: 'running'}}),
      };
    }
    if (url === '/api/robot-profiles') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({active: 'x1', profiles: [], standard_topics: {}})};
    }
    return {ok: true, status: 200, text: async () => '{}', json: async () => ({})};
  };

  class FakeWS {
    constructor() { this.readyState = 1; }
    send() {}
    close() {}
  }

  const timers = [];
  const ctx = vm.createContext({
    window: dom.window,
    document: doc,
    location: dom.window.location,
    navigator: dom.window.navigator,
    localStorage: dom.window.localStorage,
    FormData: dom.window.FormData,
    Option: dom.window.Option,
    Event: dom.window.Event,
    CustomEvent: dom.window.CustomEvent,
    HTMLElement: dom.window.HTMLElement,
    WebSocket: FakeWS,
    fetch: fetchMock,
    structuredClone,
    setTimeout: (fn) => { const id = timers.length + 1; timers.push(id); void fn; return id; },
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
    requestAnimationFrame: (fn) => { fn(); return 1; },
    console,
    Date,
    Math,
    JSON,
    Number,
    String,
    Boolean,
    Array,
    Object,
    Map,
    Set,
    Promise,
    Error,
    RegExp,
    encodeURIComponent,
    decodeURIComponent,
    parseFloat,
    parseInt,
  });
  ctx.globalThis = ctx;

  try {
    vm.runInContext(appCode, ctx);
    await vm.runInContext('init()', ctx);
    for (const numInput of doc.querySelectorAll('input[type="number"][data-path]')) {
      if (!String(numInput.value || '').trim()) numInput.value = '10';
    }

    // Mutate a numeric field and recording directory in DOM, then click #saveConfig while server returns 409.
    const heartbeatInput = doc.querySelector('input[data-path="ros.intervention.peer_heartbeat_timeout_sec"]');
    assert.ok(heartbeatInput);
    heartbeatInput.value = '4.5';
    doc.querySelector('#topicRecordingDirectory').value = 'runtime/rejected_dir';

    await doc.querySelector('#saveConfig').onclick();
    // Scoped #saveConfig must NOT leak unsaved #topics recording directory!
    assert.equal(lastPutBody.ros.recording.directory, 'runtime/orig');
    assert.equal(lastPutBody.ros.intervention.peer_heartbeat_timeout_sec, 4.5);
    // In-memory global config MUST roll back to serverCfg!
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/orig');
    assert.equal(vm.runInContext('config.ros.intervention.peer_heartbeat_timeout_sec', ctx), 1.0);

    // Same rollback protection on #saveCameras and #saveRecording when server rejects PUT,
    // and scoped #saveRecording must NOT leak unsaved #config peer_heartbeat_timeout_sec!
    await doc.querySelector('#saveCameras').onclick();
    assert.equal(lastPutBody.ros.intervention.peer_heartbeat_timeout_sec, 1.0);
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/orig');
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(lastPutBody.ros.recording.directory, 'runtime/rejected_dir');
    assert.equal(lastPutBody.ros.intervention.peer_heartbeat_timeout_sec, 1.0);
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/orig');

    // Once server accepts PUT /api/config (200 OK), each scoped save persists only its own page's fields!
    rejectPut = false;
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/rejected_dir');
    assert.equal(vm.runInContext('config.ros.intervention.peer_heartbeat_timeout_sec', ctx), 1.0);
    for (const numInput of doc.querySelectorAll('input[type="number"][data-path]')) {
      if (!String(numInput.value || '').trim()) numInput.value = '10';
    }
    heartbeatInput.value = '4.5';
    await doc.querySelector('#saveConfig').onclick();
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/rejected_dir');
    assert.equal(vm.runInContext('config.ros.intervention.peer_heartbeat_timeout_sec', ctx), 4.5);
  } finally {
    dom.window.close();
  }
});

test('round4: dismissing 1Hz recent_subsystem_error card suppresses subsequent 5s watchBadge log popup for same error and surfaces newer error', async () => {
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
    maxVisible: 3,
  });

  let pollIdx = 0;
  const logPolls = [
    // Initial baseline at t=0s before fault occurs.
    {session_id: 's-bidir', summary: [{subsystem: 'vr', recent_errors: 0, latest_error: null}]},
    // 5s poll arrives AFTER operator already dismissed the 1Hz recent_subsystem_error card for id 21.
    {
      session_id: 's-bidir',
      summary: [{
        subsystem: 'vr',
        recent_errors: 1,
        latest_error: {
          id: 21,
          level: 'error',
          source: 'vr_gateway',
          kind: 'vr_input_fault',
          message: '[vr] [ERROR] no VR pose data for 645 ms',
        },
      }],
    },
    // Next 5s poll brings a genuinely NEW error id 22 -> must pop up!
    {
      session_id: 's-bidir',
      summary: [{
        subsystem: 'vr',
        recent_errors: 2,
        latest_error: {
          id: 22,
          level: 'error',
          source: 'vr_gateway',
          kind: 'vr_input_fault',
          message: '[vr] [ERROR] no VR pose data for 920 ms',
        },
      }],
    },
  ];

  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    watcher = watchBadge(navLink, {
      fetch: () => Promise.resolve(response(logPolls[Math.min(pollIdx++, logPolls.length - 1)])),
      alertCenter: center,
      interval: 5000,
    });
    await settle();
    assert.equal(center.size(), 0);

    // At t=1s: 1Hz WS status push surfaces recent_subsystem_error for error id 21 first.
    center.syncBlockers({
      state: 'warning',
      items: [{
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'vr',
        title: 'vr 子系统近期有 1 条错误',
        detail: '[vr] [ERROR] no VR pose data for 645 ms',
        latest_error_id: 21,
      }],
    });
    assert.equal(center.size(), 1);

    // At t=2s: Operator dismisses the 1Hz blocker popup card.
    stack.querySelector('.alert-popup-close').click();
    assert.equal(center.size(), 0);

    // At t=5s: watchBadge polls /api/logs and sees error id 21 (translated to Chinese hint) -> MUST stay suppressed!
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 0);

    // Also verify detail-matching fallback when latest_error_id is absent on blocker card.
    center.syncBlockers({
      state: 'warning',
      items: [{
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'hardware',
        title: 'hardware 子系统近期有 1 条错误',
        detail: '[marvin] [ERROR] servo overload code 9',
      }],
    });
    assert.equal(center.size(), 1);
    stack.querySelector('.alert-popup-close').click();
    assert.equal(
      center.pushLogEntry({
        level: 'error',
        source: 'hardware/marvin',
        subsystem: 'hardware',
        message: '[marvin] [ERROR] servo overload code 9',
      }),
      false,
    );

    // At t=10s: watchBadge polls /api/logs and sees newer error id 22 -> MUST pop up!
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1);
    assert.match(stack.textContent, /920 ms/);
  } finally {
    if (watcher) watcher.dispose();
    center.dispose();
    global.setTimeout = origSetTimeout;
    global.clearTimeout = origClearTimeout;
    dom.window.close();
  }
});

test('round5: recent_subsystem_error does not re-pop on 5-minute count decay and syncs with Logs page focus clear & session reload', async () => {
  const dom = new JSDOM(
    '<a data-page="logs"></a><div id="diagnosticLogsPanel"></div><div id="alertPopupStack"></div>',
    {url: 'http://localhost/#overview'},
  );
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const stack = doc.getElementById('alertPopupStack');
  const timers = createMockTimers();
  const center = createAlertCenter(stack, {
    window: dom.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    maxVisible: 3,
  });

  // Case A: 5-minute sliding-window count decay ("2 条错误" -> "1 条错误", same latest_error_id: 42).
  center.syncBlockers({
    session_id: 's-decay',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 2 条错误',
      detail: 'servo fault 42',
      latest_error_id: 42,
    }],
  });
  assert.equal(center.size(), 1);
  // While still visible (e.g. hovered), title updates in place if count changes without re-creating card.
  center.syncBlockers({
    session_id: 's-decay',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 1 条错误',
      detail: 'servo fault 42',
      latest_error_id: 42,
    }],
  });
  assert.equal(center.size(), 1);
  assert.match(stack.querySelector('.alert-popup-title').textContent, /1 条错误/);

  // Re-seed with count=2, let 9s auto-dismiss expire, then decay count 2 -> 1 at t=5min.
  center.clear();
  center.syncBlockers({
    session_id: 's-decay',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 2 条错误',
      detail: 'servo fault 42',
      latest_error_id: 42,
    }],
  });
  assert.equal(center.size(), 1);
  timers.fireAll(); // 9s warning auto-dismiss
  assert.equal(center.size(), 0);

  // Older error id 41 slides out of 5-min window; latest_error_id is still 42 -> MUST NOT re-pop!
  center.syncBlockers({
    session_id: 's-decay',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 1 条错误',
      detail: 'servo fault 42',
      latest_error_id: 42,
    }],
  });
  assert.equal(center.size(), 0);

  // Genuinely new error id 43 arrives -> pops immediately.
  center.syncBlockers({
    session_id: 's-decay',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 2 条错误',
      detail: 'servo fault 43',
      latest_error_id: 43,
    }],
  });
  assert.equal(center.size(), 1);

  // Case B: Pre-saved localStorage cleared state suppresses 1Hz syncBlockers before watchBadge polls,
  // and clicking "一键清错" on the Logs panel immediately prunes active floating recent_subsystem_error cards.
  dom.window.localStorage.setItem(
    'hc_diag_cleared_v1:s-clear',
    JSON.stringify({allBeforeId: 50, bySubsystem: {vr: 60}}),
  );
  // Session switches from s-decay -> s-clear via 1Hz syncBlockers first:
  // id 50 (<= allBeforeId 50) and vr id 60 (<= bySubsystem.vr 60) must NOT pop!
  center.syncBlockers({
    session_id: 's-clear',
    state: 'warning',
    items: [
      {
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'hardware',
        title: 'hardware 子系统近期有 1 条错误',
        detail: 'old cleared fault 50',
        latest_error_id: 50,
      },
      {
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'vr',
        title: 'vr 子系统近期有 1 条错误',
        detail: 'cleared vr fault 60',
        latest_error_id: 60,
      },
    ],
  });
  assert.equal(center.size(), 0);

  // Newer hardware error id 55 (> 50) pops as expected.
  center.syncBlockers({
    session_id: 's-clear',
    state: 'warning',
    items: [{
      code: 'recent_subsystem_error',
      severity: 'warning',
      subsystem: 'hardware',
      title: 'hardware 子系统近期有 1 条错误',
      detail: 'fresh fault 55',
      latest_error_id: 55,
    }],
  });
  assert.equal(center.size(), 1);

  // Mount Logs panel for session s-clear and click "一键清错" -> active card for id 55 disappears immediately
  // and subsequent 1Hz syncBlockers for id 55 stays suppressed.
  const logsPayload = {
    session_id: 's-clear',
    cursor: 55,
    entries: [{
      id: 55,
      time: '2026-12-26T04:00:00.000Z',
      level: 'error',
      source: 'hardware/marvin',
      subsystem: 'hardware',
      kind: 'fault',
      message: 'fresh fault 55',
    }],
    priority_entries: [],
    incidents: [],
    summary: [{
      subsystem: 'hardware',
      total: 1,
      errors: 1,
      warnings: 0,
      recent_errors: 1,
      latest_error: {id: 55, level: 'error', source: 'hardware/marvin', message: 'fresh fault 55'},
    }],
  };
  const panel = mount(doc.getElementById('diagnosticLogsPanel'), {
    fetch: (url) => {
      if (String(url).includes('/api/logs/sessions')) {
        return Promise.resolve(response({current_session_id: 's-clear', sessions: [{id: 's-clear', current: true}]}));
      }
      return Promise.resolve(response(logsPayload));
    },
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
  });
  try {
    await panel.refresh();
    await settle();
    const clearBtn = doc.querySelector('.diagnostic-log-clear-btn');
    assert.ok(clearBtn && !clearBtn.hidden);
    clearBtn.click();
    // Floating card for id 55 is pruned immediately via subscribeClearedChange!
    assert.equal(center.size(), 0);
    // Subsequent 1Hz status push for id 55 stays suppressed.
    center.syncBlockers({
      session_id: 's-clear',
      state: 'warning',
      items: [{
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'hardware',
        title: 'hardware 子系统近期有 1 条错误',
        detail: 'fresh fault 55',
        latest_error_id: 55,
      }],
    });
    assert.equal(center.size(), 0);
  } finally {
    if (panel && panel.dispose) panel.dispose();
    center.dispose();
    dom.window.close();
  }
});

test('round6: source switches sync config & select without save overwrite, E-Stop works during blocker resume & status error, and 503/409 handle persisted vs pre-mutated recording rules', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const appCode = fs.readFileSync(path.join(__dirname, '../middleware/core/static/app.js'), 'utf8')
    .replace(/init\(\);\s*$/, '');
  const vm = require('node:vm');

  let liveSource = 'vr';
  let outputEnabled = false;
  let statusShouldFail = false;
  let putMode = 'ok'; // 'ok' | '409' | '503'
  let releaseResume = null;
  let lastPutBody = null;
  const calls = [];

  const baseCfg = {
    server: {host: '0.0.0.0', port: 8080},
    vr: {listen_port: 9000, web_pose_hz: 30},
    safety: {enabled: true, stop_on_startup: true},
    robot_profiles: {active: 'x1', root: 'adapters/robots'},
    ros: {
      domain_id: 79,
      command_mux: {source: 'vr', hardware_ready_timeout_sec: 1.0},
      intervention: {
        legacy_topics: false,
        automatic_recording: true,
        first_point_jump_rad: 0.35,
        max_target_error_rad: 0.5,
        max_arm_velocity_rad_s: 1.0,
        max_arm_acceleration_rad_s2: 4.0,
        peer_heartbeat_timeout_sec: 1.0,
      },
      recording: {directory: 'runtime/orig', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
      subscriptions: [],
    },
    camera: {enabled: false, codec: 'H264', width: 640, height: 400, fps: 30, bitrate_mbps: 2, fec: {enabled: false}, streams: []},
    simulation: {headless: true, with_control: true},
  };

  const makeStatusPayload = () => ({
    safety_stop_active: !outputEnabled,
    ros: {
      state: 'running',
      domain_id: 79,
      subscriptions: [],
      messages: 5,
      command_mux: {source: liveSource, output_enabled: outputEnabled},
      ownership: {session_id: 's-r6', epoch: 1, state: 'OFF', dagger_enabled: false, peers: {motion: true, teleop: true}},
    },
    active_blockers: {state: 'ready', headline: '就绪', items: []},
  });

  const fetchMock = async (url, opts) => {
    const method = (opts && opts.method) || 'GET';
    calls.push({url, method});
    if (url === '/api/auth/status') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({auth_required: false, authenticated: true})};
    }
    if (url === '/api/config' && method === 'GET') {
      return {ok: true, status: 200, text: async () => JSON.stringify(baseCfg), json: async () => structuredClone(baseCfg)};
    }
    if (url === '/api/status') {
      if (statusShouldFail) {
        return {ok: false, status: 500, text: async () => '{"error":"status timeout"}', json: async () => ({error: 'status timeout'})};
      }
      const st = makeStatusPayload();
      return {ok: true, status: 200, text: async () => JSON.stringify(st), json: async () => st};
    }
    if (url === '/api/teleop/source' && method === 'POST') {
      const req = JSON.parse(opts.body);
      liveSource = req.source;
      return {ok: true, status: 202, text: async () => JSON.stringify({accepted: true, source: liveSource}), json: async () => ({accepted: true, source: liveSource})};
    }
    if (url === '/api/safety/resume' && method === 'POST') {
      if (releaseResume) {
        await new Promise(resolve => { releaseResume.wait = resolve; });
      }
      outputEnabled = true;
      return {ok: true, status: 202, text: async () => '{"accepted":true}', json: async () => ({accepted: true})};
    }
    if (url === '/api/safety/stop' && method === 'POST') {
      outputEnabled = false;
      return {ok: true, status: 202, text: async () => '{"accepted":true}', json: async () => ({accepted: true})};
    }
    if (url === '/api/config' && method === 'PUT') {
      lastPutBody = JSON.parse(opts.body);
      if (putMode === '409') {
        const body = JSON.stringify({ok: false, code: 'RECORDING_ACTIVE', reason: '录制中禁止保存'});
        return {ok: false, status: 409, text: async () => body, json: async () => JSON.parse(body)};
      }
      if (putMode === '503') {
        const body = JSON.stringify({
          ok: false,
          config: lastPutBody,
          error: '配置已保存，但控制进程启动失败；输出保持停止',
          control_runtime: {state: 'failed', error: 'launch failed'},
        });
        return {ok: false, status: 503, text: async () => body, json: async () => JSON.parse(body)};
      }
      return {
        ok: true,
        status: 200,
        text: async () => JSON.stringify({ok: true, config: lastPutBody, control_runtime: {state: 'running'}}),
        json: async () => ({ok: true, config: structuredClone(lastPutBody), control_runtime: {state: 'running'}}),
      };
    }
    if (url === '/api/robot-profiles') {
      return {
        ok: true,
        status: 200,
        text: async () => '{}',
        json: async () => ({active: 'x1', profiles: [], standard_topics: {joint_state: '/observation/joint_states'}}),
      };
    }
    return {ok: true, status: 200, text: async () => '{}', json: async () => ({})};
  };

  let lastWs = null;
  class FakeWS {
    constructor() {
      this.readyState = 1;
      lastWs = this;
    }
    send() {}
    close() {}
  }

  const ctx = vm.createContext({
    window: dom.window,
    document: doc,
    location: dom.window.location,
    navigator: dom.window.navigator,
    localStorage: dom.window.localStorage,
    FormData: dom.window.FormData,
    Option: dom.window.Option,
    Event: dom.window.Event,
    CustomEvent: dom.window.CustomEvent,
    HTMLElement: dom.window.HTMLElement,
    WebSocket: FakeWS,
    fetch: fetchMock,
    structuredClone,
    setTimeout: () => 1,
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
    requestAnimationFrame: (fn) => { fn(); return 1; },
    console,
    Date,
    Math,
    JSON,
    Number,
    String,
    Boolean,
    Array,
    Object,
    Map,
    Set,
    Promise,
    Error,
    RegExp,
    encodeURIComponent,
    decodeURIComponent,
    parseFloat,
    parseInt,
  });
  ctx.globalThis = ctx;

  try {
    vm.runInContext(appCode, ctx);
    await vm.runInContext('init()', ctx);
    for (const numInput of doc.querySelectorAll('input[type="number"][data-path]')) {
      if (!String(numInput.value || '').trim()) numInput.value = '10';
    }

    // 1. P1-3 (frontend): Switching control source via button updates state.config AND <select data-path="ros.command_mux.source">
    // so saving cameras/recording does NOT overwrite live source back to 'vr'.
    const srcSelect = doc.querySelector('[data-path="ros.command_mux.source"]');
    assert.equal(srcSelect.value, 'vr');
    await doc.querySelector('#sourceMotion').onclick();
    assert.equal(srcSelect.value, 'motion');
    assert.equal(vm.runInContext('config.ros.command_mux.source', ctx), 'motion');

    await doc.querySelector('#saveCameras').onclick();
    assert.equal(lastPutBody.ros.command_mux.source, 'motion');

    // WS control_source broadcast from another tab also updates <select> & state.config!
    liveSource = 'exoskeleton';
    lastWs.onmessage({data: JSON.stringify({kind: 'control_source', payload: {source: 'exoskeleton'}})});
    await settle();
    assert.equal(srcSelect.value, 'exoskeleton');
    assert.equal(vm.runInContext('config.ros.command_mux.source', ctx), 'exoskeleton');

    // Manual unsaved dropdown edit on #config sets dirty='1' so 1Hz status push does NOT clobber user's pending selection.
    srcSelect.value = 'vr';
    srcSelect.dispatchEvent(new dom.window.Event('change'));
    await vm.runInContext('refreshStatus()', ctx);
    assert.equal(srcSelect.value, 'vr');

    // 2. P1-4: While executeBlockerAction('resume_safety') is in flight, #stopButton MUST be enabled in E-Stop mode
    // and clicking it MUST fire POST /api/safety/stop immediately!
    const stopBtn = doc.querySelector('#stopButton');
    outputEnabled = false;
    await vm.runInContext('refreshStatus()', ctx);
    assert.equal(stopBtn.textContent, '解除急停');

    const gate = {};
    releaseResume = gate;
    const resumeTask = vm.runInContext("executeBlockerAction('resume_safety')", ctx);
    await settle();
    assert.equal(stopBtn.disabled, false);
    assert.equal(stopBtn.textContent, '急停');
    const stopCountBefore = calls.filter(c => c.url === '/api/safety/stop').length;
    await stopBtn.onclick();
    assert.equal(calls.filter(c => c.url === '/api/safety/stop').length, stopCountBefore + 1);
    releaseResume = null;
    gate.wait();
    await resumeTask;

    // Also when /api/status fails (safetyOutputEnabled === null), #stopButton stays enabled and fires POST /api/safety/stop!
    statusShouldFail = true;
    await vm.runInContext('refreshStatus()', ctx);
    assert.equal(stopBtn.textContent, '急停状态未知');
    assert.equal(stopBtn.disabled, false);
    const stopBeforeUnknown = calls.filter(c => c.url === '/api/safety/stop').length;
    await stopBtn.onclick();
    assert.equal(calls.filter(c => c.url === '/api/safety/stop').length, stopBeforeUnknown + 1);
    statusShouldFail = false;
    await vm.runInContext('refreshStatus()', ctx);

    // 3. P1-5b: Pre-mutated recording rules (setTopicRecording mutating config.ros.subscriptions before click)
    // roll back to server persistedConfig ([]) on 409!
    vm.runInContext("setTopicRecording('/custom/pre_mutated', 'std_msgs/msg/String', true)", ctx);
    assert.equal(vm.runInContext('config.ros.subscriptions.length', ctx), 1);
    putMode = '409';
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(vm.runInContext('config.ros.subscriptions.length', ctx), 0);

    // 4. P1-5a: On 503 where server ALREADY persisted payload.config on disk, state.config retains payload.config!
    putMode = '503';
    doc.querySelector('#topicRecordingDirectory').value = 'runtime/persisted_despite_503';
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(vm.runInContext('config.ros.recording.directory', ctx), 'runtime/persisted_despite_503');
    // P2-6: 503 toast preserves top-level persisted message alongside control_runtime.error!
    assert.ok(
      doc.querySelector('#toast').textContent.includes('配置已保存，但控制进程启动失败；输出保持停止'),
      `unexpected 503 toast: ${doc.querySelector('#toast').textContent}`
    );
    assert.ok(doc.querySelector('#toast').textContent.includes('launch failed'));
  } finally {
    dom.window.close();
  }
});

test('round7: resetSafetyTuningDefaults dirty flag, configAction busy lock, camera rename rollback, and alert center session/order invariants', async () => {
  const html = fs.readFileSync(
    path.join(__dirname, '../middleware/core/static/index.html'),
    'utf8'
  );
  const appCode = fs.readFileSync(
    path.join(__dirname, '../middleware/core/static/app.js'),
    'utf8'
  ).replace(/init\(\);\s*$/, '');
  const vm = require('node:vm');
  const dom = new JSDOM(html, {url: 'http://localhost/#config'});
  const doc = dom.window.document;

  let putGate = null;
  let putShould409 = false;
  let recordingNow = false;
  const baseCfg = {
    robot_profiles: {active: 'x1'},
    server: {host: '127.0.0.1', port: 8080},
    ros: {
      domain_id: 79,
      node_name: 'hc_teleop_middleware',
      command_mux: {source: 'motion'},
      intervention: {peer_heartbeat_timeout_sec: 1.0, hardware_ready_timeout_sec: 0.5, recording_enabled: false},
      recording: {directory: 'runtime/orig', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
      subscriptions: [
        {enabled: true, topic: '/cam/orig/compressed', type: 'sensor_msgs/msg/CompressedImage', max_hz: 0, outputs: ['record']},
      ],
    },
    vr: {listen_host: '0.0.0.0', listen_port: 9001, web_pose_hz: 20, input_timeout_ms: 500},
    safety: {stop_on_startup: true, stop_on_disconnect: true, max_arm_velocity_rad_s: 1.5, max_hand_velocity_rad_s: 3.0},
    camera: {
      enabled: true,
      encoder_backend: 'x264',
      codec: 'H264',
      fec: {enabled: false},
      streams: [
        {id: 'head', name: '头部相机', enabled: true, topic: '/cam/orig/compressed', width: 640, height: 400, fps: 30, codec: 'H264'},
      ],
    },
    simulation: {headless: true, with_control: true},
  };

  const fetchMock = async (url, opts) => {
    const method = (opts && opts.method) || 'GET';
    if (url === '/api/auth/status') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({auth_required: false, authenticated: true})};
    }
    if (url === '/api/config' && method === 'GET') {
      return {ok: true, status: 200, text: async () => JSON.stringify(baseCfg), json: async () => structuredClone(baseCfg)};
    }
    if (url.startsWith('/api/config/defaults')) {
      const defs = {profile_id: 'x1', defaults: {'ros.command_mux.source': 'vr', 'safety.max_arm_velocity_rad_s': 1.2}};
      return {ok: true, status: 200, text: async () => JSON.stringify(defs), json: async () => defs};
    }
    if (url === '/api/status') {
      const st = {
        safety_stop_active: false,
        recording: {recording: recordingNow, messages: 0},
        ros: {
          state: 'running',
          domain_id: 79,
          subscriptions: [],
          messages: 5,
          command_mux: {source: 'motion', output_enabled: true},
          ownership: {session_id: 's-r7', epoch: 1, state: 'OFF', dagger_enabled: false, peers: {}},
        },
        active_blockers: {state: 'ready', headline: '就绪', items: []},
      };
      return {ok: true, status: 200, text: async () => JSON.stringify(st), json: async () => st};
    }
    if (url === '/api/config' && method === 'PUT') {
      if (putGate) {
        await new Promise(resolve => { putGate.release = resolve; });
      }
      if (putShould409) {
        const body = JSON.stringify({ok: false, code: 'RECORDING_ACTIVE', reason: '请先停止当前录制，再修改并应用系统配置'});
        return {ok: false, status: 409, text: async () => body, json: async () => JSON.parse(body)};
      }
      const parsed = JSON.parse(opts.body);
      return {
        ok: true,
        status: 200,
        text: async () => JSON.stringify({ok: true, config: parsed, control_runtime: {state: 'running'}}),
        json: async () => ({ok: true, config: structuredClone(parsed), control_runtime: {state: 'running'}}),
      };
    }
    if (url === '/api/robot-profiles') {
      return {ok: true, status: 200, text: async () => '{}', json: async () => ({active: 'x1', profiles: [], standard_topics: {}})};
    }
    return {ok: true, status: 200, text: async () => '{}', json: async () => ({})};
  };

  class FakeWS {
    constructor() { this.readyState = 1; }
    send() {}
    close() {}
  }

  const ctx = vm.createContext({
    window: dom.window,
    document: doc,
    location: dom.window.location,
    navigator: dom.window.navigator,
    localStorage: dom.window.localStorage,
    FormData: dom.window.FormData,
    Option: dom.window.Option,
    Event: dom.window.Event,
    CustomEvent: dom.window.CustomEvent,
    HTMLElement: dom.window.HTMLElement,
    WebSocket: FakeWS,
    fetch: fetchMock,
    structuredClone,
    setTimeout: () => 1,
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
    requestAnimationFrame: (fn) => { fn(); return 1; },
    console, Date, Math, JSON, Number, String, Boolean, Array, Object, Map, Set, Promise, Error, RegExp,
    encodeURIComponent, decodeURIComponent, parseFloat, parseInt,
  });
  ctx.globalThis = ctx;

  try {
    vm.runInContext(appCode, ctx);
    await vm.runInContext('init()', ctx);
    for (const numInput of doc.querySelectorAll('input[type="number"][data-path]')) {
      if (!String(numInput.value || '').trim()) numInput.value = '10';
    }

    // 1. P2-5a: #resetSafetyTuningDefaults sets dirty='1' so 1Hz status push (live source='motion')
    // does NOT overwrite the restored 'vr' select value before #saveConfig!
    const srcSelect = doc.querySelector('[data-path="ros.command_mux.source"]');
    assert.equal(srcSelect.value, 'motion');
    await doc.querySelector('#resetSafetyTuningDefaults').onclick();
    assert.equal(srcSelect.value, 'vr');
    assert.equal(srcSelect.dataset.dirty, '1');
    await vm.runInContext('refreshStatus()', ctx);
    assert.equal(srcSelect.value, 'vr');

    // 2. P2-5c: configAction engages global isControlBusy() while in flight (disabling source/config buttons
    // while keeping #stopButton E-Stop enabled!), and dynamically respects recording state on completion!
    putGate = {};
    const savePromise = doc.querySelector('#saveConfig').onclick();
    await settle();
    assert.equal(vm.runInContext('isControlBusy()', ctx), true);
    assert.equal(doc.querySelector('#saveCameras').disabled, true);
    assert.equal(doc.querySelector('#sourceVr').disabled, true);
    assert.equal(doc.querySelector('#stopButton').disabled, false);
    // Simulate recording starting WHILE configAction is in flight: #saveRecording must stay disabled in finally!
    recordingNow = true;
    await vm.runInContext('refreshStatus()', ctx);
    putGate.release();
    putGate = null;
    await savePromise;
    assert.equal(vm.runInContext('isControlBusy()', ctx), false);
    assert.equal(doc.querySelector('#saveCameras').disabled, false);
    assert.equal(doc.querySelector('#saveRecording').disabled, true);
    recordingNow = false;
    await vm.runInContext('refreshStatus()', ctx);
    assert.equal(doc.querySelector('#saveRecording').disabled, false);

    // 3. P2-6: Renaming a camera-bound custom topic and hitting 409 extracts payload.reason cleanly
    // AND restores 1号相机 select back to '/cam/orig/compressed' instead of wiping it to ''!
    const headCamSelect = doc.querySelector('[data-camera-select="head"]');
    assert.equal(headCamSelect.value, '/cam/orig/compressed');
    vm.runInContext(`
      config.ros.subscriptions[0].topic = '/cam/renamed/compressed';
      config.camera.streams[0].topic = '/cam/renamed/compressed';
      document.querySelector('[data-camera-select="head"]').options[1].value = '/cam/renamed/compressed';
      renderCameraTopicOptions();
    `, ctx);
    assert.equal(doc.querySelector('[data-camera-select="head"]').value, '/cam/renamed/compressed');
    putShould409 = true;
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(doc.querySelector('#toast').textContent, '请先停止当前录制，再修改并应用系统配置');
    assert.equal(doc.querySelector('[data-camera-select="head"]').value, '/cam/orig/compressed');
  } finally {
    dom.window.close();
  }

  // 4. P2-7: Alert center session rotation startup alerts, retired session anti-ping-pong,
  // newest-to-oldest close entryId monotonicity, and temporary blocked-masking memory!
  const dom2 = new JSDOM('<a data-page="logs"></a><div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const doc2 = dom2.window.document;
  Object.defineProperty(doc2, 'hidden', {get: () => false});
  const timers = createMockTimers();
  const center = createAlertCenter(doc2.getElementById('alertPopupStack'), {
    window: dom2.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    maxVisible: 3,
    warnAutoDismissMs: 9000,
  });
  const polls = [
    {session_id: 'sess-1', summary: [{subsystem: 'control', recent_errors: 0, latest_error: null}]},
    // Live session rotation to sess-2 with startup error id=1 in its VERY FIRST poll -> must NOT be swallowed!
    {
      session_id: 'sess-2',
      summary: [{
        subsystem: 'control',
        recent_errors: 1,
        latest_error: {id: 1, level: 'error', source: 'ctrl', kind: 'startup_err', message: '[ctrl] [ERROR] startup fault on sess-2'},
      }],
    },
    // Delayed out-of-order response from retired sess-1 -> must be ignored without clearing sess-2 card!
    {session_id: 'sess-1', summary: []},
  ];
  let idx = 0;
  const origSetTimeout = global.setTimeout;
  const origClearTimeout = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;
  let watcher;
  try {
    watcher = watchBadge(doc2.querySelector('a'), {
      alertCenter: center,
      interval: 5000,
      fetch: async () => {
        const p = polls[Math.min(idx++, polls.length - 1)];
        return {ok: true, json: async () => p};
      },
    });
    await settle();
    assert.equal(center.size(), 0);
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1, 'startup error in first poll of rotated session must pop immediately');
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1, 'out-of-order retired session poll must not clear active session cards');
    // Stale /api/status syncBlockers carrying retired sess-1 must also be ignored without flashing old blockers!
    center.syncBlockers({
      session_id: 'sess-1',
      items: [{code: 'stale_blocker', severity: 'blocked', subsystem: 'ros', title: '旧会话阻塞', detail: 'stale'}],
    });
    assert.equal(center.size(), 1);

    // Newest-to-oldest close on two distinct log cards in same subsystem keeps max entryId=12!
    center.clear();
    center.pushLogEntry({id: 10, level: 'error', subsystem: 'hardware', source: 'drv', kind: 'k_old', message: 'unmatched fault ten'});
    center.pushLogEntry({id: 12, level: 'error', subsystem: 'hardware', source: 'drv', kind: 'k_new', message: 'unmatched fault twelve'});
    assert.equal(center.size(), 2);
    const closeBtns = doc2.querySelectorAll('#alertPopupStack .alert-popup-close');
    // Prepend puts id=12 first (top) and id=10 second (bottom); close top-to-bottom!
    closeBtns[0].click();
    closeBtns[1].click();
    assert.equal(center.size(), 0);
    center.syncBlockers({
      session_id: 'sess-2',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'hardware', latest_error_id: 12, title: 'hardware 子系统近期有 2 条错误', detail: 'unmatched fault twelve'}],
    });
    assert.equal(center.size(), 0, 'closing older card second must not regress dismissedSubsystems.entryId below 12');

    // 9s auto-dismissed recent_subsystem_error (id=42) masked temporarily by a blocked item does NOT re-pop!
    center.syncBlockers({
      session_id: 'sess-2',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'camera', latest_error_id: 42, title: 'camera 子系统近期有 1 条错误', detail: 'cam timeout 42'}],
    });
    assert.equal(center.size(), 1);
    timers.fireAll();
    assert.equal(center.size(), 0);
    // Temporary blocked item on camera masks recent_subsystem_error on next 1Hz tick
    center.syncBlockers({
      session_id: 'sess-2',
      items: [{code: 'topic_no_data', severity: 'blocked', subsystem: 'camera', title: '相机无数据', detail: 'no frames'}],
    });
    assert.equal(center.size(), 1);
    // Blocked item resolves and recent_subsystem_error (still id=42) returns -> must stay suppressed!
    center.syncBlockers({
      session_id: 'sess-2',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'camera', latest_error_id: 42, title: 'camera 子系统近期有 1 条错误', detail: 'cam timeout 42'}],
    });
    assert.equal(center.size(), 0);
    // New error id=43 on camera -> pops immediately!
    center.syncBlockers({
      session_id: 'sess-2',
      items: [{code: 'recent_subsystem_error', severity: 'warning', subsystem: 'camera', latest_error_id: 43, title: 'camera 子系统近期有 2 条错误', detail: 'cam timeout 43'}],
    });
    assert.equal(center.size(), 1);
    await settle();
  } finally {
    if (watcher) watcher.dispose();
    await settle();
    center.dispose();
    global.setTimeout = origSetTimeout;
    global.clearTimeout = origClearTimeout;
    dom2.window.close();
  }
});

test('round8: first-paint E-Stop, abort in-flight resume on E-Stop, single WS across LAN auth, cross-page config sync, and alert/log session sync', async () => {
  // 1. Verify index.html #stopButton is NOT disabled on first paint!
  const fs = require('node:fs');
  const htmlText = fs.readFileSync(path.join(__dirname, '..', 'middleware', 'core', 'static', 'index.html'), 'utf8');
  const stopBtnTag = (htmlText.match(/<button[^>]*id="stopButton"[^>]*>/) || [])[0] || '';
  assert.ok(stopBtnTag, 'index.html must define #stopButton');
  assert.ok(!/\bdisabled\b/i.test(stopBtnTag), '#stopButton must be clickable immediately on first paint');

  const dom = new JSDOM(`<!doctype html><html><body>
    <button id="stopButton" disabled>获取急停状态…</button>
    <div id="toast"></div>
    <i id="connectionDot"></i><span id="connectionText"></span>
    <div id="globalBlockerBanner" hidden>
      <span id="globalBlockerBadge" hidden></span>
      <strong id="globalBlockerHeadline"></strong>
      <div id="globalBlockerDetails"></div>
      <div id="globalBlockerActions"><button type="button" id="globalBlockerLogsBtn" hidden>查看运行日志</button></div>
    </div>
    <section id="config">
      <select id="robotProfileSelect"><option value="bad_p">Bad</option><option value="x1">X1</option></select>
      <div id="profileDetail"></div>
      <span id="activeProfileBadge"></span>
      <button id="activateProfile"></button>
      <button id="deleteProfile"></button>
      <button id="saveConfig"></button>
      <input type="checkbox" data-path="simulation.with_control" checked>
      <input type="checkbox" data-path="simulation.debug_joints">
      <select data-path="ros.command_mux.source">
        <option value="vr">vr</option><option value="motion">motion</option><option value="exoskeleton">exoskeleton</option>
      </select>
    </section>
    <button id="saveCameras"></button>
    <button id="saveRecording"></button>
    <input type="checkbox" data-path="camera.enabled" checked>
    <tbody id="cameraStreamCards"></tbody>
    <tbody id="recordingRows"></tbody>
    <tbody id="standardTopicRows"></tbody>
    <dialog id="recordingEditDialog"><form id="recordingEditForm">
      <h2 id="recordingEditTitle"></h2>
      <input id="recordTopic"><select id="recordType"><option value="sensor_msgs/msg/CompressedImage">sensor_msgs/msg/CompressedImage</option></select>
      <input id="recordMaxHz" value="30"><input id="recordDescription" value="head">
      <p id="recordingEditError"></p>
    </form></dialog>
    <input id="simulationViewEnabled" type="checkbox">
    <section id="simulationView" hidden><div id="simulationViewCanvas"></div></section>
    <p id="simulationViewStatus"></p><span id="simulationState"></span><p id="simulationProfile"></p>
    <p id="simulationError"></p><pre id="simulationLogs"></pre>
    <button id="startSimulation"></button><button id="restartSimulation"></button><button id="stopSimulation"></button>
  </body></html>`, {url: 'http://localhost/#overview'});

  const doc = dom.window.document;
  doc.getElementById('recordingEditDialog').showModal = function () { this.open = true; };
  doc.getElementById('recordingEditDialog').close = function () { this.open = false; };

  const prevDoc = global.document;
  const prevWin = global.window;
  const prevLoc = global.location;
  const prevFetch = global.fetch;
  const prevWS = global.WebSocket;
  global.document = doc;
  global.window = dom.window;
  global.location = dom.window.location;

  const calls = [];
  let resumeAbortSignal = null;
  let releaseResume = null;
  let statusStopped = false;
  let safetyGen = 3;
  const wsInstances = [];

  class FakeWebSocket {
    constructor(url) {
      this.url = url;
      this.readyState = 0;
      this.closedCount = 0;
      wsInstances.push(this);
    }
    send() {}
    close() {
      this.closedCount += 1;
      this.readyState = 3;
      if (typeof this.onclose === 'function') this.onclose();
    }
  }
  global.WebSocket = FakeWebSocket;

  global.fetch = async (url, opts = {}) => {
    const method = opts.method || 'GET';
    const body = opts.body ? JSON.parse(opts.body) : null;
    calls.push({url, method, body});
    if (url === '/api/auth/login') {
      return {ok: true, status: 200, json: async () => ({authenticated: true})};
    }
    if (url === '/api/safety/resume') {
      resumeAbortSignal = opts.signal || null;
      await new Promise((resolve, reject) => {
        if (resumeAbortSignal?.aborted) {
          const e = new Error('The operation was aborted.');
          e.name = 'AbortError';
          reject(e);
          return;
        }
        resumeAbortSignal?.addEventListener('abort', () => {
          const e = new Error('The operation was aborted.');
          e.name = 'AbortError';
          reject(e);
        }, {once: true});
        releaseResume = resolve;
      });
      return {ok: true, status: 202, json: async () => ({accepted: true})};
    }
    if (url === '/api/safety/stop') {
      statusStopped = true;
      safetyGen += 1;
      return {ok: true, status: 202, json: async () => ({accepted: true})};
    }
    if (url === '/api/status') {
      return {
        ok: true,
        status: 200,
        json: async () => ({
          safety_stop_active: statusStopped,
          safety_reason: statusStopped ? 'dashboard emergency stop' : '',
          safety_generation: safetyGen,
          ros: {state: 'running', command_mux: {source: 'vr', output_enabled: !statusStopped}},
          active_blockers: {state: 'ready', items: []},
        }),
      };
    }
    if (url === '/api/simulation/options') {
      return {ok: true, status: 200, json: async () => ({ok: true})};
    }
    if (url === '/api/simulation/start') {
      return {ok: true, status: 200, json: async () => ({state: 'running'})};
    }
    if (url === '/api/simulation') {
      return {ok: true, status: 200, json: async () => ({state: 'running', available: true, logs: []})};
    }
    if (url === '/api/control/intervention/recover') {
      return {
        ok: true,
        status: 202,
        json: async () => ({
          accepted: true,
          ownership: {session_id: 's1', epoch: 2, state: 'FAULT', dagger_enabled: false, peers: {motion: true, teleop: true}},
          capture: null,
        }),
      };
    }
    return {ok: true, status: 200, json: async () => ({})};
  };

  try {
    const modBase = 'file://' + path.join(__dirname, '../middleware/core/static/modules/');
    const stateMod = await import(modBase + 'state.js');
    const apiMod = await import(modBase + 'api.js');
    const telemetry = await import(modBase + 'telemetry.js');
    const configMod = await import(modBase + 'config.js');
    const recMod = await import(modBase + 'recording.js');
    const simMod = await import(modBase + 'simulation.js');
    stateMod.setWs(null);
    stateMod.setWsConnected(false);
    stateMod.setControlMutationPending(false);
    stateMod.setConfigActionInFlight(false);

    // (a) Verify real app.js init() makes #stopButton clickable BEFORE blocked /api/auth/status resolves!
    {
      const vm = require('node:vm');
      const fullHtml = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
      const appBundle = fs.readFileSync(path.join(__dirname, '../middleware/core/static/app.js'), 'utf8')
        .replace(/\ninit\(\);\s*$/, '\n');
      const bootDom = new JSDOM(fullHtml, {url: 'http://localhost/#overview'});
      const bootDoc = bootDom.window.document;
      // Even if a stale cached HTML had disabled on #stopButton, init() immediately clears it before await!
      bootDoc.getElementById('stopButton').disabled = true;
      const bootCalls = [];
      const bootCtx = vm.createContext({
        window: bootDom.window,
        document: bootDoc,
        location: bootDom.window.location,
        navigator: bootDom.window.navigator,
        localStorage: bootDom.window.localStorage,
        FormData: bootDom.window.FormData,
        Option: bootDom.window.Option,
        Event: bootDom.window.Event,
        CustomEvent: bootDom.window.CustomEvent,
        HTMLElement: bootDom.window.HTMLElement,
        AbortController,
        crypto: global.crypto,
        WebSocket: FakeWebSocket,
        fetch: (u, o = {}) => {
          bootCalls.push(u);
          if (u === '/api/auth/status') return new Promise(() => {}); // Hang forever!
          return Promise.resolve({ok: true, status: 200, text: async () => '{}', json: async () => ({})});
        },
        structuredClone,
        setTimeout: () => 1,
        clearTimeout: () => {},
        setInterval: () => 1,
        clearInterval: () => {},
        requestAnimationFrame: () => 1,
        console, Date, Math, JSON, Number, String, Boolean, Array, Object, Map, Set, Promise, Error, RegExp,
        encodeURIComponent, decodeURIComponent, parseFloat, parseInt,
      });
      bootCtx.globalThis = bootCtx;
      vm.runInContext(appBundle, bootCtx);
      void vm.runInContext('init()', bootCtx);
      assert.equal(bootDoc.getElementById('stopButton').disabled, false, 'init() must enable #stopButton before awaiting /api/auth/status');
      await bootDoc.getElementById('stopButton').onclick();
      assert.ok(bootCalls.includes('/api/safety/stop'), 'clicking #stopButton while initial boot hangs must fire /api/safety/stop');
      bootDom.window.close();
      wsInstances.length = 0;
    }

    // Also renderSafetyButton({}) immediately enables #stopButton in unknown-state E-Stop mode!
    telemetry.renderSafetyButton({});
    assert.equal(doc.getElementById('stopButton').disabled, false);

    // (b) Abort in-flight /api/safety/resume when #stopButton is clicked, and send safety_generation!
    statusStopped = true;
    telemetry.renderStatus({
      safety_stop_active: true,
      safety_reason: 'startup',
      safety_generation: 3,
      ros: {state: 'running', command_mux: {source: 'vr', output_enabled: false}},
      active_blockers: {state: 'ready', items: []},
    });
    assert.equal(doc.getElementById('stopButton').textContent, '解除急停');
    const resumeTask = telemetry.toggleSafety();
    await settle();
    const resumeCall = calls.find(c => c.url === '/api/safety/resume');
    assert.ok(resumeCall);
    assert.equal(resumeCall.body.safety_generation, 3);
    assert.ok(resumeAbortSignal && resumeAbortSignal.aborted === false);
    // While resume is pending, #stopButton switches to E-Stop mode ("急停") and is clickable!
    assert.equal(doc.getElementById('stopButton').disabled, false);
    assert.equal(doc.getElementById('stopButton').textContent, '急停');
    const stopTask = telemetry.toggleSafety();
    assert.equal(resumeAbortSignal.aborted, true, 'clicking E-Stop must immediately abort in-flight /api/safety/resume');
    await Promise.all([resumeTask, stopTask]);
    assert.ok(calls.some(c => c.url === '/api/safety/stop'));
    assert.ok(!doc.getElementById('toast').classList.contains('error'), 'aborted resume must not show spurious error toast');
    assert.equal(telemetry.safetyOutputEnabled, false);

    // (c) Async recover_intervention still in FAULT does not falsely toast "已执行故障复位", and safety stop error is humanized!
    assert.match(telemetry.humanizeInterventionError('safety stop is active; clear emergency stop'), /请先点击“解除急停”/);
    telemetry.renderIntervention({session_id: 's1', epoch: 1, state: 'FAULT', dagger_enabled: false, peers: {motion: true, teleop: true}}, null);
    await telemetry.executeBlockerAction('recover_intervention');
    assert.match(doc.getElementById('toast').textContent, /已提交故障复位请求/);

    // (d) Single WebSocket across failed pre-auth WS + submitAuthToken login (cancels pending reconnect timer & closes old WS)!
    telemetry.connectWebSocket();
    assert.equal(wsInstances.length, 1);
    const firstWs = wsInstances[0];
    // Simulate 401 close scheduling a 1500ms reconnect timer
    firstWs.close();
    await apiMod.submitAuthToken('secret-lan-token');
    assert.equal(wsInstances.length, 2);
    const secondWs = wsInstances[1];
    secondWs.readyState = 1;
    if (secondWs.onopen) secondWs.onopen();
    const openSockets = wsInstances.filter(s => s.readyState < 2);
    assert.equal(openSockets.length, 1);
    assert.equal(openSockets[0], secondWs);

    // (e) Cross-page config sync: simulation options, active intervention temporary 'motion' source, and custom camera topic rename/delete!
    const initialCfg = {
      simulation: {headless: true, with_control: true, debug_joints: false},
      camera: {
        enabled: true,
        codec: 'H264',
        streams: [
          {id: 'head', name: '头部相机', enabled: true, topic: '/cam/old', codec: 'H264'},
          {id: 'overhead', name: '俯视相机', enabled: false, topic: '/cam/over', codec: 'H264'},
          {id: 'd405_left', name: '左腕相机', enabled: false, topic: '/cam/l', codec: 'H264'},
          {id: 'd405_right', name: '右腕相机', enabled: false, topic: '/cam/r', codec: 'H264'},
        ],
      },
      ros: {
        command_mux: {source: 'vr'},
        recording: {directory: 'runtime/topic_recordings', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
        subscriptions: [
          {enabled: true, topic: '/cam/old', type: 'sensor_msgs/msg/CompressedImage', max_hz: 30, outputs: ['record']},
        ],
      },
    };
    stateMod.setPersistedConfig(initialCfg);
    stateMod.setConfig(stateMod.cloneConfig(initialCfg));
    configMod.renderConfig();

    // Simulation option toggle persists into persistedConfig so collectConfig('cameras') keeps debug_joints=true!
    doc.querySelector('[data-path="simulation.debug_joints"]').checked = true;
    await simMod.simulationAction('start');
    assert.equal(stateMod.persistedConfig.simulation.debug_joints, true);

    // Temporary mux.source === 'motion' while ownership.state === 'AUTO' must NOT overwrite persistedConfig.ros.command_mux.source!
    telemetry.renderCommandMux({
      state: 'running',
      ownership: {state: 'AUTO'},
      command_mux: {source: 'motion', output_enabled: true},
    });
    assert.equal(stateMod.persistedConfig.ros.command_mux.source, 'vr');

    // Rename /cam/old -> /cam/new in Recording Editor, then collectConfig('cameras') FIRST -> must NOT resurrect /cam/old!
    recMod.openRecordingEditor(stateMod.config.ros.subscriptions[0]);
    doc.getElementById('recordTopic').value = '/cam/new';
    recMod.saveRecordingEditor({preventDefault() {}});
    const camDraftAfterRename = configMod.collectConfig('cameras');
    const subTopics = camDraftAfterRename.ros.subscriptions.map(s => s.topic);
    assert.deepEqual(subTopics, ['/cam/new']);

    // Deleting /cam/new disables the camera stream slot in config.camera.streams!
    recMod.setTopicRecording('/cam/new', 'sensor_msgs/msg/CompressedImage', false);
    assert.equal(stateMod.config.camera.streams[0].enabled, false);

    // (f) NON_MUTATING_ACTION_IDS on #globalBlockerActions & #activateProfile/#deleteProfile busy/validity lock!
    stateMod.setProfilesData({
      active: 'x1',
      profiles: [
        {id: 'bad_p', display_name: 'Bad', schema: 'invalid'},
        {id: 'x1', display_name: 'X1', schema: 'v1'},
      ],
      standard_topics: {},
    });
    doc.getElementById('robotProfileSelect').value = 'bad_p';
    configMod.renderProfileDetail();
    assert.equal(doc.getElementById('activateProfile').disabled, true);
    telemetry.syncConfigActionButtons();
    assert.equal(doc.getElementById('activateProfile').disabled, true, 'syncConfigActionButtons must not re-enable invalid profile');

    stateMod.beginControlMutation();
    telemetry.syncControlBusyUi();
    telemetry.renderGlobalBlockers({
      state: 'blocked',
      headline: 'ROS 域不匹配',
      items: [{
        code: 'ros_domain_mismatch',
        severity: 'blocked',
        subsystem: 'hardware',
        title: 'ROS 域不匹配',
        detail: 'domain mismatch',
        actions: [{id: 'open_config', label: '检查 ROS 域', primary: true}, {id: 'clear_arms', label: '机械臂清错'}],
      }],
    });
    assert.equal(doc.querySelector('#globalBlockerActions button[data-action-id="open_config"]').disabled, false);
    assert.equal(doc.querySelector('#globalBlockerActions button[data-action-id="clear_arms"]').disabled, true);
    assert.equal(doc.getElementById('deleteProfile').disabled, true);
    stateMod.endControlMutation();
    telemetry.syncControlBusyUi();
    assert.equal(doc.getElementById('deleteProfile').disabled, false);
  } finally {
    global.document = prevDoc;
    global.window = prevWin;
    global.location = prevLoc;
    global.fetch = prevFetch;
    global.WebSocket = prevWS;
    dom.window.close();
  }

  // (g) diagnostic_logs.js: Logs panel auto-follows current_session_id rotation, and watchBadge neither strips
  // [机械臂清错] from blocker:recent_subsystem_error:hardware nor re-pops the same entryId after 9s auto-dismiss!
  const domLogs = new JSDOM(`<!doctype html><html><body>
    <a data-page="logs"></a>
    <div id="diagnosticLogsPanel"></div>
    <div id="alertPopupStack"></div>
  </body></html>`, {url: 'http://localhost/#logs'});
  const docL = domLogs.window.document;
  Object.defineProperty(docL, 'hidden', {get: () => false});
  docL.getElementById('diagnosticLogsPanel').getClientRects = () => [{width: 800, height: 600}];
  const timers = createMockTimers();
  const origST = global.setTimeout;
  const origCT = global.clearTimeout;
  global.setTimeout = timers.setTimeout;
  global.clearTimeout = timers.clearTimeout;

  let curSess = 'sess-a';
  const requestedLogSessions = [];
  const logFetcher = async (url) => {
    if (url.startsWith('/api/logs/sessions')) {
      return {
        ok: true,
        json: async () => ({
          current_session_id: curSess,
          sessions: [
            {id: curSess, label: curSess, current: true},
            ...(curSess !== 'sess-a' ? [{id: 'sess-a', label: 'sess-a', current: false}] : []),
          ],
        }),
      };
    }
    if (url.startsWith('/api/logs?limit=1')) {
      return {
        ok: true,
        json: async () => ({
          session_id: curSess,
          summary: [{
            subsystem: 'hardware',
            recent_errors: 1,
            latest_error: {id: 50, kind: 'log', source: 'hc_tj_marvin_bridge', message: 'servo err 7', time: '2026-12-26T10:00:00Z'},
          }],
        }),
      };
    }
    const u = new URL(url, 'http://localhost');
    requestedLogSessions.push(u.searchParams.get('session'));
    return {
      ok: true,
      json: async () => ({session_id: u.searchParams.get('session'), entries: [], priority_entries: [], summary: [], has_more: false}),
    };
  };

  const panel = mount(docL.getElementById('diagnosticLogsPanel'), {
    fetch: logFetcher,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
  });
  const center = createAlertCenter(docL.getElementById('alertPopupStack'), {
    window: domLogs.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    onAction: () => {},
  });
  let badgeWatcher = null;
  try {
    await settle();
    assert.equal(requestedLogSessions.at(-1), 'sess-a');

    // Rotate runtime session to sess-b while sess-a remains in historical list -> panel auto-follows sess-b!
    curSess = 'sess-b';
    panel.notifySessionId('sess-b');
    await settle();
    assert.equal(requestedLogSessions.at(-1), 'sess-b');

    // Start watchBadge on sess-b (baseline has id=50? Start with empty baseline first, then emit id=50!)
    let emitErr50 = false;
    badgeWatcher = watchBadge(docL.querySelector('a'), {
      alertCenter: center,
      interval: 5000,
      fetch: async () => ({
        ok: true,
        json: async () => ({
          session_id: 'sess-b',
          summary: emitErr50
            ? [{subsystem: 'hardware', recent_errors: 1, latest_error: {id: 50, kind: 'log', source: 'drv', message: 'servo err 50'}}]
            : [],
        }),
      }),
    });
    await settle();

    // 1Hz syncBlockers arrives FIRST with blocker:recent_subsystem_error:hardware (id=50) carrying [机械臂清错]
    center.syncBlockers({
      session_id: 'sess-b',
      items: [{
        code: 'recent_subsystem_error',
        severity: 'warning',
        subsystem: 'hardware',
        latest_error_id: 50,
        title: 'hardware 子系统近期有 1 条错误',
        detail: 'servo err 50',
        actions: [{id: 'open_logs', label: '查看日志', primary: true}, {id: 'clear_arms', label: '机械臂清错'}],
      }],
    });
    assert.equal(center.size(), 1);
    assert.ok(docL.querySelector('#alertPopupStack button[data-action-id="clear_arms"]'), '[机械臂清错] must render');

    // 5s watchBadge poll arrives for the SAME id=50 (before 9s auto-dismiss):
    // upgrades the transient 9s warning card in-place into a sticky error card while keeping [机械臂清错]!
    const cardEl = docL.querySelector('#alertPopupStack .alert-popup');
    cardEl.dispatchEvent(new domLogs.window.Event('mouseenter'));
    emitErr50 = true;
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1);
    const upgradedCard = docL.querySelector('#alertPopupStack .alert-popup');
    assert.ok(upgradedCard.classList.contains('error'), 'same entryId=50 log error must upgrade 9s warning card to sticky error card');
    assert.ok(docL.querySelector('#alertPopupStack button[data-action-id="clear_arms"]'), 'watchBadge upgrade must preserve [机械臂清错]');

    // Sticky error card does NOT auto-dismiss after 9s; user closing it suppresses subsequent watchBadge polls for id=50!
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 1, 'upgraded sticky error card must not auto-dismiss after 9s');
    docL.querySelector('#alertPopupStack .alert-popup-close').click();
    assert.equal(center.size(), 0);
    timers.fireAll();
    await settle();
    assert.equal(center.size(), 0, 'dismissed entryId=50 must not pop a second time on later watchBadge poll');
  } finally {
    if (badgeWatcher) badgeWatcher.dispose();
    panel.dispose();
    center.dispose();
    global.setTimeout = origST;
    global.clearTimeout = origCT;
    domLogs.window.close();
  }
});

test('blind-review1: resume_safety post-202 status window keeps #stopButton in E-Stop, drops stale safety_generation, background 401 never modals, 3-card dedup before eviction, and #topics co-page saves', async () => {
  const vm = require('node:vm');
  const ROOT = path.resolve(__dirname, '..');

  // 1. [P2-3a] Full 3-card stack: duplicate log entryId <= existing recent_subsystem_error card MUST deduplicate
  // BEFORE evictIfNeeded so existing warning cards are NEVER evicted!
  const domCards = new JSDOM('<a data-page="logs"></a><div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const timers = createMockTimers();
  const center = createAlertCenter(domCards.window.document.getElementById('alertPopupStack'), {
    window: domCards.window,
    setTimeout: timers.setTimeout,
    clearTimeout: timers.clearTimeout,
    maxVisible: 3,
  });
  try {
    center.syncBlockers({
      session_id: 'sess-evict-1',
      items: [
        {
          code: 'recent_subsystem_error',
          severity: 'warning',
          subsystem: 'hardware',
          latest_error_id: 50,
          title: 'hardware 子系统近期有 1 条错误',
          detail: 'servo fault 50',
          actions: [{id: 'clear_arms', label: '机械臂清错', primary: true}],
        },
        {
          code: 'topic_warn_1',
          severity: 'warning',
          subsystem: 'camera',
          title: '相机帧率偏低',
          detail: '15 Hz',
        },
        {
          code: 'topic_warn_2',
          severity: 'warning',
          subsystem: 'vr',
          title: '头显延迟偏高',
          detail: '45 ms',
        },
      ],
    });
    assert.equal(center.size(), 3);
    // Same entryId=50 arrives via 5s watchBadge pushLogEntry -> upgrades warning card in-place into sticky error
    // card BEFORE evictIfNeeded so topic_warn_1 and topic_warn_2 are NEVER evicted!
    const pushed = center.pushLogEntry({
      id: 50,
      level: 'error',
      subsystem: 'hardware',
      source: 'marvin',
      message: 'servo fault 50',
      time: '2026-12-26T22:00:00Z',
    });
    assert.equal(pushed, true);
    assert.equal(center.size(), 3);
    assert.ok(domCards.window.document.querySelector('#alertPopupStack .alert-popup.error'));
    // Older entryId=49 is still ignored without evicting anything
    const pushedOlder = center.pushLogEntry({
      id: 49,
      level: 'error',
      subsystem: 'hardware',
      source: 'marvin',
      message: 'older servo fault 49',
      time: '2026-12-26T21:59:00Z',
    });
    assert.equal(pushedOlder, false);
    assert.equal(center.size(), 3);
    const titles = Array.from(
      domCards.window.document.querySelectorAll('#alertPopupStack .alert-popup-title')
    ).map(el => el.textContent);
    assert.ok(titles.some(t => t.includes('相机帧率偏低')));
    assert.ok(titles.some(t => t.includes('头显延迟偏高')));
  } finally {
    center.dispose();
    domCards.window.close();
  }

  // 2. [P1-4.1, P1-4.2, P1-4.3 & P2-3b] Full app bundle verification:
  // - After POST /api/safety/resume returns 202 while follow-up GET /api/status is still pending,
  //   #stopButton stays enabled in RED "急停" mode and clicking it fires POST /api/safety/stop!
  // - Stale safety_generation status snapshot is ignored!
  // - Background 401 on /api/simulation or /api/status does NOT open modal #hcAuthDialog!
  // - Saving #saveCameras preserves unsaved recording fields/checkboxes, and saving #saveRecording preserves unsaved camera select!
  const html = fs.readFileSync(path.join(ROOT, 'middleware/core/static/index.html'), 'utf8');
  const appSrc = fs.readFileSync(path.join(ROOT, 'middleware/core/static/app.js'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://192.168.8.10:7876/#overview', pretendToBeVisual: true});
  const doc = dom.window.document;
  let outputEnabled = false;
  let safetyGen = 5;
  let holdStatusAfterResume = null;
  let sim401 = false;
  let modalShownCount = 0;
  const apiCalls = [];

  dom.window.HTMLDialogElement.prototype.showModal = function () {
    this.open = true;
    modalShownCount += 1;
  };
  dom.window.HTMLDialogElement.prototype.close = function () {
    this.open = false;
  };

  let savedCfg = {
    server: {host: '0.0.0.0', port: 7876, auth: {token: '***'}},
    safety: {enabled: true, stop_on_startup: true, stop_topic: '/control/emergency_stop'},
    vr: {web_pose_hz: 30},
    robot_profiles: {root: 'adapters/robots', active: 'x1'},
    simulation: {headless: false},
    camera: {
      enabled: true,
      codec: 'H264',
      fec: {enabled: false},
      streams: [
        {id: 'head', enabled: true, topic: '/cam/head/compressed', codec: 'H264'},
        {id: 'overhead', enabled: false, topic: '', codec: 'H264'},
        {id: 'd405_left', enabled: false, topic: '', codec: 'H264'},
        {id: 'd405_right', enabled: false, topic: '', codec: 'H264'},
      ],
    },
    ros: {
      domain_id: 14,
      command_mux: {source: 'vr', hardware_ready_timeout_sec: 0.5},
      intervention: {peer_heartbeat_timeout_sec: 0.5},
      recording: {directory: 'runtime/topic_recordings', format: 'mcap', lerobot_fps: 15, lerobot_task: '遥操作'},
      subscriptions: [
        {topic: '/cam/head/compressed', type: 'sensor_msgs/msg/CompressedImage', outputs: ['record']},
        {topic: '/cam/wrist/compressed', type: 'sensor_msgs/msg/CompressedImage', outputs: []},
      ],
    },
  };

  class FakeWS {
    constructor() {
      this.readyState = 1;
      setTimeout(() => this.onopen?.(), 0);
    }
    send() {}
    close() { this.readyState = 3; }
  }

  const ctx = vm.createContext({
    window: dom.window,
    document: doc,
    location: dom.window.location,
    localStorage: dom.window.localStorage,
    WebSocket: FakeWS,
    AbortController: dom.window.AbortController,
    FormData: dom.window.FormData,
    Event: dom.window.Event,
    CustomEvent: dom.window.CustomEvent,
    Option: dom.window.Option,
    crypto: globalThis.crypto,
    requestAnimationFrame: fn => setTimeout(fn, 0),
    setTimeout,
    clearTimeout,
    setInterval: () => 1,
    clearInterval: () => {},
    console,
    fetch: async (url, options = {}) => {
      const method = (options.method || 'GET').toUpperCase();
      apiCalls.push({method, url, body: options.body ? JSON.parse(options.body) : null});
      if (url === '/api/auth/status') {
        return {ok: true, status: 200, json: async () => ({auth_required: true, authenticated: true})};
      }
      if (url === '/api/simulation') {
        if (sim401) {
          return {ok: false, status: 401, text: async () => JSON.stringify({code: 'AUTH_REQUIRED'})};
        }
        return {ok: true, status: 200, json: async () => ({state: 'stopped', available: true, logs: [], runtime_mode: 'simulation'})};
      }
      if (url === '/api/config' && method === 'GET') {
        return {ok: true, status: 200, json: async () => JSON.parse(JSON.stringify(savedCfg))};
      }
      if (url === '/api/config' && method === 'PUT') {
        savedCfg = JSON.parse(options.body);
        return {
          ok: true,
          status: 200,
          json: async () => ({
            ok: true,
            config: JSON.parse(JSON.stringify(savedCfg)),
            control_runtime: {state: 'running', profile_id: 'x1'},
          }),
        };
      }
      if (url === '/api/robot-profiles') {
        return {ok: true, status: 200, json: async () => ({active: 'x1', profiles: [{id: 'x1', display_name: 'X1', schema: 'v1'}], standard_topics: {}})};
      }
      if (url === '/api/safety/resume') {
        outputEnabled = true;
        safetyGen += 1;
        return {ok: true, status: 202, json: async () => ({accepted: true})};
      }
      if (url === '/api/safety/stop') {
        outputEnabled = false;
        safetyGen += 1;
        return {ok: true, status: 202, json: async () => ({accepted: true})};
      }
      if (url === '/api/status') {
        if (holdStatusAfterResume) {
          await new Promise(resolve => { holdStatusAfterResume.release = resolve; });
        }
        const snapGen = safetyGen;
        const snapOut = outputEnabled;
        return {
          ok: true,
          status: 200,
          json: async () => ({
            safety_generation: snapGen,
            safety_stop_active: !snapOut,
            active_blockers: {session_id: 'sess-main-1', state: snapOut ? 'ready' : 'blocked', items: []},
            ros: {state: 'running', domain_id: 14, command_mux: {source: 'vr', output_enabled: snapOut}, ownership: {state: 'OFF'}},
            vr: {state: 'running'},
            camera: {state: 'disabled'},
          }),
        };
      }
      return {ok: true, status: 200, json: async () => ({})};
    },
  });
  ctx.globalThis = ctx;
  dom.window.fetch = ctx.fetch;

  const settle = async () => {
    for (let i = 0; i < 6; i++) await new Promise(r => setTimeout(r, 5));
  };

  try {
    vm.runInContext(appSrc.replace(/\binit\(\);?\s*$/, ''), ctx);
    await vm.runInContext('init()', ctx);
    await settle();

    const stopBtn = doc.querySelector('#stopButton');
    assert.equal(stopBtn.textContent, '解除急停');

    // [P1-4.3] Background simulation poll hitting 401 after cookie expiry MUST NOT pop modal dialog!
    sim401 = true;
    await vm.runInContext('loadSimulation({ background: true })', ctx);
    assert.equal(modalShownCount, 0);
    sim401 = false;

    // [P1-4.1] Trigger executeBlockerAction('resume_safety'): POST /api/safety/resume returns 202 immediately
    // (robot actuators are now LIVE!), while follow-up GET /api/status is still in flight.
    holdStatusAfterResume = {};
    const blockerResumeTask = vm.runInContext("executeBlockerAction('resume_safety')", ctx);
    await settle();
    assert.equal(apiCalls.filter(c => c.url === '/api/safety/resume').length, 1);
    // In this post-202 pre-/api/status window, #stopButton MUST STILL be RED "急停" and clickable!
    assert.equal(stopBtn.disabled, false);
    assert.equal(stopBtn.textContent, '急停');
    holdStatusAfterResume.release();
    holdStatusAfterResume = null;
    await stopBtn.onclick();
    await blockerResumeTask;
    assert.equal(apiCalls.filter(c => c.url === '/api/safety/stop').length, 1);
    assert.equal(apiCalls.filter(c => c.url === '/api/safety/resume').length, 1);
    assert.equal(stopBtn.textContent, '解除急停');

    // [P1-4.2] Advance to live output (safety_generation: 8), then feed stale safety_generation: 7 snapshot -> ignored!
    await vm.runInContext("renderStatus({safety_generation: 8, safety_stop_active: false, active_blockers: {session_id: 'sess-main-1', state: 'ready', items: []}, ros: {state: 'running', command_mux: {source: 'vr', output_enabled: true}, ownership: {state: 'OFF'}}})", ctx);
    assert.equal(stopBtn.textContent, '急停');
    await vm.runInContext("renderStatus({safety_generation: 7, safety_stop_active: true, active_blockers: {session_id: 'sess-main-1', state: 'blocked', items: []}, ros: {state: 'running', command_mux: {source: 'vr', output_enabled: false}, ownership: {state: 'OFF'}}})", ctx);
    assert.equal(stopBtn.textContent, '急停', 'stale safety_generation snapshot must not flip #stopButton back to 解除急停');

    // [P2-3b] #topics co-page saves:
    // Edit recording task input WITHOUT saving recording, then save cameras -> unsaved recording task stays intact!
    doc.querySelector('#topicRecordingLerobotTask').value = '未保存的新任务名';
    vm.runInContext("config.ros.subscriptions[1].outputs = ['record'];", ctx);
    await doc.querySelector('#saveCameras').onclick();
    assert.equal(doc.querySelector('#topicRecordingLerobotTask').value, '未保存的新任务名');
    assert.deepEqual(Array.from(vm.runInContext('config.ros.subscriptions[1].outputs', ctx)), ['record']);

    // Edit 3号相机 select WITHOUT saving cameras, then save recording -> unsaved 3号相机 select choice stays intact!
    const wristSelect = doc.querySelector('[data-camera-select="d405_left"]');
    wristSelect.value = '/cam/wrist/compressed';
    assert.equal(wristSelect.value, '/cam/wrist/compressed');
    await doc.querySelector('#saveRecording').onclick();
    assert.equal(doc.querySelector('[data-camera-select="d405_left"]').value, '/cam/wrist/compressed');
  } finally {
    dom.window.close();
  }
});

test('blind-review2: non-showModal dialogs keep #stopButton clickable, TimeoutError reconciles status, null status fetch keeps button state, #saveConfig/#saveCameras stay isolated, and poll guards prevent stacking', async () => {
  const vm = require('node:vm');
  const ROOT = path.resolve(__dirname, '..');
  const html = fs.readFileSync(path.join(ROOT, 'middleware/core/static/index.html'), 'utf8');
  const appSrc = fs.readFileSync(path.join(ROOT, 'middleware/core/static/app.js'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://192.168.8.10:7876/#overview', pretendToBeVisual: true});
  const doc = dom.window.document;

  let showModalCalls = 0;
  dom.window.HTMLDialogElement.prototype.showModal = function () {
    showModalCalls += 1;
    this.open = true;
  };
  dom.window.HTMLDialogElement.prototype.show = function () {
    this.open = true;
    this.setAttribute('open', '');
  };
  dom.window.HTMLDialogElement.prototype.close = function () {
    this.open = false;
    this.removeAttribute('open');
    this.dispatchEvent(new dom.window.Event('close'));
  };

  let outputEnabled = false;
  let safetyGen = 10;
  let failConfigSave = false;
  let resumeHang = false;
  let status401 = false;
  let holdSimFetch = null;
  let simFetchCount = 0;
  let statusFetchResolvers = [];
  let holdStatusQueue = false;

  let savedCfg = {
    server: {host: '0.0.0.0', port: 7876, auth: {token: '***'}},
    safety: {enabled: true, stop_on_startup: true, stop_topic: '/control/emergency_stop'},
    vr: {web_pose_hz: 30},
    robot_profiles: {root: 'adapters/robots', active: 'x1'},
    simulation: {headless: true},
    camera: {
      enabled: true,
      codec: 'H264',
      fec: {enabled: false},
      streams: [
        {id: 'head', enabled: true, topic: '/cam/head/compressed', codec: 'H264'},
        {id: 'overhead', enabled: false, topic: '', codec: 'H264'},
        {id: 'd405_left', enabled: false, topic: '', codec: 'H264'},
        {id: 'd405_right', enabled: false, topic: '', codec: 'H264'},
      ],
    },
    ros: {
      domain_id: 14,
      command_mux: {source: 'vr', hardware_ready_timeout_sec: 0.5},
      intervention: {peer_heartbeat_timeout_sec: 0.5},
      recording: {directory: 'runtime/topic_recordings', format: 'mcap', lerobot_fps: 15, lerobot_task: '默认任务'},
      subscriptions: [
        {topic: '/cam/head/compressed', type: 'sensor_msgs/msg/CompressedImage', outputs: ['record']},
        {topic: '/custom/imu', type: 'sensor_msgs/msg/Imu', outputs: ['record']},
        {topic: '/custom/wrench', type: 'geometry_msgs/msg/WrenchStamped', outputs: ['record']},
      ],
    },
  };

  const wsInstances = [];
  class FakeWS {
    constructor() {
      this.readyState = 1;
      wsInstances.push(this);
      setTimeout(() => { if (this.onopen) this.onopen(); }, 0);
    }
    send() {}
    close() { this.readyState = 3; }
  }

  const ctx = vm.createContext({
    window: dom.window,
    document: doc,
    location: dom.window.location,
    localStorage: dom.window.localStorage,
    FormData: dom.window.FormData,
    Event: dom.window.Event,
    AbortController,
    WebSocket: FakeWS,
    requestAnimationFrame: fn => setTimeout(fn, 0),
    setTimeout,
    clearTimeout,
    setInterval: () => 1,
    clearInterval: () => {},
    console,
    fetch: async (url, options = {}) => {
      const method = (options.method || 'GET').toUpperCase();
      if (url === '/api/auth/status') {
        return {ok: true, status: 200, json: async () => ({auth_required: true, authenticated: true})};
      }
      if (url === '/api/simulation') {
        simFetchCount += 1;
        if (holdSimFetch) {
          await new Promise(resolve => { holdSimFetch.release = resolve; });
        }
        return {ok: true, status: 200, json: async () => ({state: 'stopped', available: true, logs: [], runtime_mode: 'simulation'})};
      }
      if (url === '/api/config' && method === 'GET') {
        return {ok: true, status: 200, json: async () => JSON.parse(JSON.stringify(savedCfg))};
      }
      if (url === '/api/config' && method === 'PUT') {
        if (failConfigSave) {
          return {ok: false, status: 400, text: async () => JSON.stringify({error: 'bad domain'})};
        }
        savedCfg = JSON.parse(options.body);
        return {
          ok: true,
          status: 200,
          json: async () => ({
            ok: true,
            config: JSON.parse(JSON.stringify(savedCfg)),
            control_runtime: {state: 'running', profile_id: 'x1'},
          }),
        };
      }
      if (url === '/api/robot-profiles') {
        return {ok: true, status: 200, json: async () => ({active: 'x1', profiles: [{id: 'x1', display_name: 'X1', schema: 'v1'}], standard_topics: {}})};
      }
      if (url === '/api/safety/resume') {
        if (resumeHang) {
          return new Promise((_resolve, reject) => {
            options.signal?.addEventListener?.('abort', () => {
              const e = new Error('aborted');
              e.name = 'AbortError';
              reject(e);
            });
          });
        }
        outputEnabled = true;
        safetyGen += 1;
        return {ok: true, status: 202, json: async () => ({accepted: true})};
      }
      if (url === '/api/safety/stop') {
        outputEnabled = false;
        safetyGen += 1;
        return {ok: true, status: 202, json: async () => ({accepted: true})};
      }
      if (url === '/api/status') {
        if (status401) {
          return {ok: false, status: 401, text: async () => JSON.stringify({code: 'AUTH_REQUIRED'})};
        }
        const snapGen = safetyGen;
        const snapOut = outputEnabled;
        const makeResp = () => ({
          ok: true,
          status: 200,
          json: async () => ({
            safety_generation: snapGen,
            safety_stop_active: !snapOut,
            active_blockers: {session_id: 'sess-b2-1', state: snapOut ? 'ready' : 'blocked', items: []},
            ros: {state: 'running', domain_id: 14, command_mux: {source: 'vr', output_enabled: snapOut}, ownership: {state: 'OFF'}},
            vr: {state: 'running'},
            camera: {state: 'disabled'},
          }),
        });
        if (holdStatusQueue) {
          return new Promise(resolve => { statusFetchResolvers.push(() => resolve(makeResp())); });
        }
        return makeResp();
      }
      return {ok: true, status: 200, json: async () => ({})};
    },
  });
  ctx.globalThis = ctx;
  dom.window.fetch = ctx.fetch;

  const settle = async () => {
    for (let i = 0; i < 6; i++) await new Promise(r => setTimeout(r, 5));
  };

  try {
    vm.runInContext(appSrc.replace(/\binit\(\);?\s*$/, ''), ctx);
    await vm.runInContext('init()', ctx);
    await settle();

    // 1. [P1-7] Opening dialogs NEVER calls showModal(), sets body.hc-dialog-open + #hcDialogBackdrop,
    // keeps #stopButton clickable, and Escape closes the dialog cleanly!
    doc.querySelector('#openImportProfile').onclick();
    const importDlg = doc.querySelector('#importProfileDialog');
    assert.equal(importDlg.open, true);
    assert.equal(showModalCalls, 0, 'dialogs must NEVER call showModal()');
    assert.ok(doc.body.classList.contains('hc-dialog-open'));
    assert.ok(doc.getElementById('hcDialogBackdrop') && !doc.getElementById('hcDialogBackdrop').hidden);
    doc.dispatchEvent(new dom.window.KeyboardEvent('keydown', {key: 'Escape'}));
    assert.equal(importDlg.open, false);
    assert.ok(!doc.body.classList.contains('hc-dialog-open'));

    // 2. [P2-1 & P1-7] Concurrent fetchStatusSnapshot returning null during stop settlement MUST NOT
    // overwrite #stopButton to "急停状态未知", and 401 during settlement MUST NOT pop #hcAuthDialog!
    outputEnabled = true;
    safetyGen = 11;
    await vm.runInContext("renderStatus({safety_generation: 11, safety_stop_active: false, active_blockers: {session_id: 'sess-b2-1', state: 'ready', items: []}, ros: {state: 'running', domain_id: 14, command_mux: {source: 'vr', output_enabled: true}, ownership: {state: 'OFF'}}})", ctx);
    assert.equal(doc.querySelector('#stopButton').textContent, '急停');
    holdStatusQueue = true;
    statusFetchResolvers = [];
    const stopTask = doc.querySelector('#stopButton').onclick();
    await settle();
    // Simulate WS safety_stop kicking off a newer concurrent refreshStatus (fetchId N+1)
    wsInstances[0].onmessage({data: JSON.stringify({kind: 'safety_stop', payload: {}})});
    await settle();
    assert.equal(statusFetchResolvers.length, 2);
    // Resolve N+1 FIRST, then resolve N (which returns null from fetchStatusSnapshot)!
    statusFetchResolvers[1]();
    await settle();
    statusFetchResolvers[0]();
    holdStatusQueue = false;
    await stopTask;
    assert.equal(doc.querySelector('#stopButton').textContent, '解除急停', 'concurrent null settlement fetch must not reset #stopButton to 急停状态未知');

    // Settlement 401 must NOT pop #hcAuthDialog (background: true)!
    outputEnabled = true;
    safetyGen = 13;
    await vm.runInContext("renderStatus({safety_generation: 13, safety_stop_active: false, active_blockers: {session_id: 'sess-b2-1', state: 'ready', items: []}, ros: {state: 'running', domain_id: 14, command_mux: {source: 'vr', output_enabled: true}, ownership: {state: 'OFF'}}})", ctx);
    status401 = true;
    await doc.querySelector('#stopButton').onclick();
    assert.equal(doc.getElementById('hcAuthDialog'), null, '401 during safety settlement must not open blocking auth dialog');
    assert.equal(showModalCalls, 0);
    status401 = false;

    // 3. [P2-2] loadSimulation({ background: true }) re-entrancy guard prevents stacking!
    const beforeSim = simFetchCount;
    holdSimFetch = {};
    const pSim1 = vm.runInContext('loadSimulation({ background: true })', ctx);
    const pSim2 = vm.runInContext('loadSimulation({ background: true })', ctx);
    const pSim3 = vm.runInContext('loadSimulation({ background: true })', ctx);
    await settle();
    assert.equal(simFetchCount - beforeSim, 1, 'concurrent background loadSimulation ticks must not stack');
    holdSimFetch.release();
    holdSimFetch = null;
    await Promise.all([pSim1, pSim2, pSim3]);

    // 4. [P2-3] #saveConfig preserves unsaved #topics edits (both success & failure);
    // #saveCameras does NOT flush non-camera pendingTopicRenames or resurrect unsaved deleted recording topics!
    doc.querySelector('#topicRecordingLerobotTask').value = '未保存任务A';
    // Unsaved delete of /custom/wrench and unsaved rename of /custom/imu -> /custom/imu_v2
    vm.runInContext(`
      config.ros.subscriptions = config.ros.subscriptions.filter(s => s.topic !== '/custom/wrench');
      const imuSub = config.ros.subscriptions.find(s => s.topic === '/custom/imu');
      imuSub.topic = '/custom/imu_v2';
      recordTopicRename('/custom/imu', '/custom/imu_v2');
    `, ctx);
    // Save #saveConfig (success) -> unsaved #topics edits stay intact!
    await doc.querySelector('#saveConfig').onclick();
    assert.equal(doc.querySelector('#topicRecordingLerobotTask').value, '未保存任务A');
    assert.ok(!vm.runInContext("config.ros.subscriptions.some(s => s.topic === '/custom/wrench')", ctx));
    assert.equal(vm.runInContext("pendingTopicRenames.get('/custom/imu')", ctx), '/custom/imu_v2');

    // Save #saveConfig (validation failure 400) -> unsaved #topics edits STILL stay intact!
    failConfigSave = true;
    await doc.querySelector('#saveConfig').onclick();
    failConfigSave = false;
    assert.equal(doc.querySelector('#topicRecordingLerobotTask').value, '未保存任务A');
    assert.ok(!vm.runInContext("config.ros.subscriptions.some(s => s.topic === '/custom/wrench')", ctx));
    assert.equal(vm.runInContext("pendingTopicRenames.get('/custom/imu')", ctx), '/custom/imu_v2');

    // Save #saveCameras -> MUST NOT flush /custom/imu -> /custom/imu_v2 rename OR resurrect deleted /custom/wrench!
    await doc.querySelector('#saveCameras').onclick();
    assert.ok(!savedCfg.ros.subscriptions.some(s => s.topic === '/custom/imu_v2'), '#saveCameras must not flush unrelated custom topic rename');
    assert.ok(savedCfg.ros.subscriptions.some(s => s.topic === '/custom/imu'));
    assert.ok(!vm.runInContext("config.ros.subscriptions.some(s => s.topic === '/custom/wrench')", ctx), '#saveCameras must not resurrect deleted recording topic');
    assert.equal(vm.runInContext("pendingTopicRenames.get('/custom/imu')", ctx), '/custom/imu_v2');
  } finally {
    dom.window.close();
  }
});

test('step2: zero-dependency signals.js reactivity and telemetry computed busy/estop signals', async () => {
  const vm = require('node:vm');
  const repoRoot = path.resolve(__dirname, '..');
  const signalsMod = await import(
    'file://' + path.join(repoRoot, 'middleware/core/static/modules/signals.js')
  );
  const { signal, computed, effect, batch } = signalsMod;

  const a = signal(1);
  const b = signal(2);
  const sum = computed(() => a.value + b.value);
  const observed = [];
  const dispose = effect(() => {
    observed.push(sum.value);
  });
  assert.deepEqual(observed, [3]);

  batch(() => {
    a.value = 10;
    b.value = 20;
  });
  assert.deepEqual(observed, [3, 30], 'batch() must coalesce dependent effect notifications');
  assert.equal(sum.value, 30);

  dispose();
  a.value = 99;
  assert.deepEqual(observed, [3, 30], 'disposed effect must stop subscribing');

  // computed.peek() must NOT register reactive subscriptions on an enclosing effect
  const p = signal(1);
  const doubled = computed(() => p.value * 2);
  const peekRuns = [];
  const disposePeek = effect(() => {
    peekRuns.push(doubled.peek());
  });
  assert.deepEqual(peekRuns, [2]);
  p.value = 5;
  assert.deepEqual(peekRuns, [2], 'computed.peek() must not subscribe enclosing effect');
  assert.equal(doubled.peek(), 10);
  disposePeek();

  // Verify bundled app.js wires globalThis.hcSignals (isControlBusy, isEmergencyStopMode, wsConnected)
  const appSource = fs
    .readFileSync(path.join(repoRoot, 'middleware/core/static/app.js'), 'utf8')
    .replace(/\binit\(\);\s*$/, '');
  const dom = new JSDOM(`<!doctype html><html><body>
    <button id="stopButton"></button>
    <span id="connectionDot"></span><span id="connectionText"></span>
  </body></html>`, { url: 'http://127.0.0.1:8080/' });
  try {
    const ctx = vm.createContext({
      window: dom.window,
      document: dom.window.document,
      location: dom.window.location,
      navigator: dom.window.navigator,
      console,
      setTimeout,
      clearTimeout,
      setInterval,
      clearInterval,
      AbortController,
      Event: dom.window.Event,
      CustomEvent: dom.window.CustomEvent,
      HTMLElement: dom.window.HTMLElement,
      fetch: async () => ({ ok: true, status: 200, json: async () => ({}) }),
      WebSocket: class { constructor() { this.readyState = 1; } close() {} send() {} },
    });
    ctx.globalThis = ctx;
    vm.runInContext(appSource, ctx);
    assert.ok(ctx.hcSignals, 'globalThis.hcSignals should be exposed by bundled app.js');
    assert.equal(ctx.hcSignals.isControlBusy.value, false);
    assert.equal(ctx.hcSignals.isEmergencyStopMode.value, true);
    assert.equal(ctx.hcSignals.wsConnected.value, false);

    vm.runInContext('beginControlMutation(); setWsConnected(true);', ctx);
    assert.equal(ctx.hcSignals.isControlBusy.value, true);
    assert.equal(ctx.hcSignals.wsConnected.value, true);

    vm.runInContext(`
      endControlMutation();
      renderSafetyButton({ state: 'running', command_mux: { output_enabled: false } });
    `, ctx);
    assert.equal(ctx.hcSignals.isControlBusy.value, false);
    assert.equal(ctx.hcSignals.isEmergencyStopMode.value, false);
  } finally {
    dom.window.close();
  }
});
