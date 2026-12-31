const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
let JSDOM = null;
try { ({JSDOM} = require('jsdom')); } catch (_) {}
if (!JSDOM) {
  test('overview alerts suite skipped when jsdom is not installed', {skip: 'jsdom not installed'}, () => {});
  return;
}
const {watchBadge, explainEntry} = require('../middleware/core/static/diagnostic_logs.js');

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

test('dashboard removes floating alert UI while keeping logs, safety, and confirmation UI', () => {
  const dir = path.join(__dirname, '../middleware/core/static');
  const dom = new JSDOM(fs.readFileSync(path.join(dir, 'index.html'), 'utf8'));
  try {
    const doc = dom.window.document;
    assert.equal(doc.querySelector('#alertPopupStack, .alert-popup-stack'), null);
    assert.ok(doc.querySelector('#globalBlockerBanner'));
    assert.ok(doc.querySelector('#stopButton'));
    assert.ok(doc.querySelector('#toast[role="status"]'));
    assert.ok(doc.querySelector('nav a[href="#logs"]'));
    assert.ok(doc.querySelector('#precheckWarningDialog'));
    for (const name of ['styles.css', 'diagnostic_logs.js', 'modules/telemetry.js', 'app.js']) {
      const source = fs.readFileSync(path.join(dir, name), 'utf8');
      assert.equal(/alert-popup|alertPopupStack|TeleopAlerts|createAlertCenter/.test(source), false, name);
    }
  } finally {
    dom.window.close();
  }
});

test('new errors update the log badge without floating messages or navigation', async () => {
  const dom = new JSDOM('<a data-page="logs"></a><div id="alertPopupStack"></div>', {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  Object.defineProperty(doc, 'hidden', {get: () => false});
  const navLink = doc.querySelector('a');
  const stack = doc.getElementById('alertPopupStack');
  const timers = createMockTimers();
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
    watcher = watchBadge(navLink, {fetch: () => Promise.resolve(response(pollPayload())), interval: 5000});
    await settle();
    assert.equal(watcher.badge.hidden, true);
    phase = 2;
    timers.fireAll();
    await settle();
    assert.equal(watcher.badge.textContent, '1');
    assert.equal(watcher.badge.hidden, false);
    assert.match(navLink.title, /1 条错误/);
    assert.match(explainEntry(newErr).title, /VR 位姿数据断流/);
    assert.match(explainEntry({...newWarn, level: 'warning'}).title, /速度限幅已截断/);
    assert.equal(stack.childElementCount, 0, 'an old dashboard shell must not regain floating alerts');
    assert.equal(dom.window.location.hash, '#overview');
  } finally {
    if (watcher) watcher.dispose();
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
  global.document = doc;
  global.window = dom.window;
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
    assert.equal(doc.querySelector('.alert-popup'), null);
    assert.ok(doc.getElementById('stopButton'));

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
    dom.window.close();
  }
});

test('telemetry humanizes intervention errors and exposes blocker action buttons on banner', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const appUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/telemetry.js');
  const prevDoc = global.document;
  const prevWin = global.window;
  global.document = doc;
  global.window = dom.window;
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
    assert.equal(doc.querySelector('.alert-popup-actions'), null);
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

test('renderGlobalBlockers preserves identical DOM nodes across 1s ticks and shared lock blocks concurrent mutations', async () => {
  const html = fs.readFileSync(path.join(__dirname, '../middleware/core/static/index.html'), 'utf8');
  const dom = new JSDOM(html, {url: 'http://localhost/#overview'});
  const doc = dom.window.document;
  const telemetryUrl = 'file://' + path.join(__dirname, '../middleware/core/static/modules/telemetry.js') + '?audit=1';
  const prevDoc = global.document;
  const prevWin = global.window;
  const prevFetch = global.fetch;
  const prevCrypto = global.crypto;
  const calls = [];
  let releaseSecond = null;

  global.document = doc;
  global.window = dom.window;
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

    // Without a fresh safetyOutputEnabled === false snapshot, resume_safety must refresh status instead of blindly resuming.
    await telemetry.executeBlockerAction('resume_safety');
    assert.equal(calls.filter(c => c.url === '/api/safety/resume').length, 0);

    // Seed fresh safetyOutputEnabled === false, then verify shared lock blocks concurrent mutations.
    telemetry.renderSafetyButton({state: 'running', command_mux: {output_enabled: false}});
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
