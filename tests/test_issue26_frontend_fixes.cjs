const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');

const APP_JS = fs
  .readFileSync(path.join(__dirname, '..', 'middleware', 'core', 'static', 'app.js'), 'utf8')
  .replace(/init\(\);\s*$/, '');

function element(tag = 'div') {
  let _text = '';
  const classSet = new Set();
  const el = {
    tag,
    children: [],
    style: {},
    dataset: {},
    hidden: false,
    disabled: false,
    className: '',
    classList: {
      add(...names) { names.forEach(n => classSet.add(n)); el.className = [...classSet].join(' '); },
      remove(...names) { names.forEach(n => classSet.delete(n)); el.className = [...classSet].join(' '); },
      toggle(name, force) {
        const on = force === undefined ? !classSet.has(name) : Boolean(force);
        if (on) classSet.add(name); else classSet.delete(name);
        el.className = [...classSet].join(' ');
        return on;
      },
      contains(name) { return classSet.has(name); },
    },
    get textContent() {
      if (_text) return _text;
      return this.children.map(c => (typeof c === 'string' ? c : c.textContent || '')).join('');
    },
    set textContent(v) {
      _text = String(v ?? '');
      if (_text === '') this.children = [];
    },
    append(...items) { this.children.push(...items); },
    prepend(...items) { this.children.unshift(...items); },
    setAttribute(key, value) { this[key] = value; },
    removeAttribute(key) { delete this[key]; },
    addEventListener() {},
    removeEventListener() {},
    querySelector() { return null; },
    querySelectorAll() { return []; },
    remove() { this.removed = true; },
    focus() {},
  };
  return el;
}

function createHarness({ precheckResponse = null, files = [] } = {}) {
  const ids = [
    'startRecordingBtn', 'stopRecordingBtn', 'precheckWarningDialog', 'precheckWarningSummary',
    'precheckIssueRows', 'confirmForceStartBtn', 'connectionDot', 'connectionText',
    'datasetRows', 'datasetsSummary', 'datasetsTitle', 'datasetFormatTabs',
    'datasetMcapCount', 'datasetLerobotCount', 'datasetBundleCount', 'selectAllDatasets',
    'selectedDatasetCount', 'batchDeleteDatasets', 'batchEditDatasets', 'batchDownloadDatasets',
    'datasetSortSelect', 'datasetSearchInput', 'datasetFilterRobot', 'datasetFilterStatus',
    'datasetFilterTag', 'datasetFilterDuration', 'datasetFilterTime', 'datasetDateRange',
    'datasetFilterDateFrom', 'datasetFilterDateTo', 'datasetFilterReset', 'stopButton',
  ];
  const fields = Object.fromEntries(ids.map(id => ['#' + id, element()]));
  fields['#datasetSortSelect'].value = 'time_desc';

  const toasts = [];
  const apiCalls = [];
  const sockets = [];
  const timers = [];

  class FakeWebSocket {
    constructor(url) {
      this.url = url;
      this.readyState = 1;
      sockets.push(this);
    }
    send() {}
    close() { this.readyState = 3; }
  }

  const locationObj = { hash: '#datasets', protocol: 'http:', host: '127.0.0.1:7876' };
  const doc = {
    visibilityState: 'visible',
    body: element('body'),
    querySelector: sel => fields[sel] || null,
    querySelectorAll: () => [],
    getElementById: id => fields['#' + id] || null,
    createElement: tag => element(tag),
    addEventListener() {},
  };

  const ctx = vm.createContext({
    document: doc,
    window: { location: locationObj, addEventListener() {} },
    location: locationObj,
    WebSocket: FakeWebSocket,
    console,
    Date,
    setTimeout: (fn, ms) => { const t = { fn, ms }; timers.push(t); return t; },
    clearTimeout: () => {},
    setInterval: () => 1,
    clearInterval: () => {},
    confirm: () => true,
  });
  ctx.globalThis = ctx;
  vm.runInContext(APP_JS, ctx);

  ctx.toast = (msg, isError = false) => toasts.push({ msg, isError: Boolean(isError) });
  ctx.openSafeDialog = dlg => { dlg.opened = true; };
  ctx.closeSafeDialog = dlg => { dlg.opened = false; };
  ctx.openSafeConfirmDialog = async () => true;
  let refreshCount = 0;
  ctx.refreshStatus = async () => { refreshCount += 1; };
  ctx.api = async (url, options = {}) => {
    apiCalls.push({ url, options });
    if (url === '/api/recording/precheck') return precheckResponse;
    if (url.startsWith('/api/recordings?')) return { files, format_counts: { mcap: 0, lerobot: 0, bundle: files.length } };
    return { ok: true };
  };

  return { ctx, fields, toasts, apiCalls, sockets, timers, getRefreshCount: () => refreshCount };
}

test('[P2-1] precheck dialog renders disk_low and clock_skew accurately and hides force-start on disk_low', async () => {
  const precheckResponse = {
    ok: true,
    ready: false,
    can_force: false,
    topic_count: 14,
    reason: '磁盘可用空间不足 (剩余 4.25 GB < 最低 10.0 GB)，已阻断录制',
    storage: { free_gb: 4.25, thresholds: { block_start_free_gb: 10.0 } },
    issues: [
      { topic: 'disk', kind: 'disk_low', state: 'disk_low', reason: '剩余空间低于 10 GB' },
      { topic: '/observation/cameras/head/color/compressed', kind: 'clock_skew', state: 'clock_skew', skew_ms: 4820, reason: '相机时钟偏移 4.8s' },
    ],
  };
  const { ctx, fields } = createHarness({ precheckResponse });
  let forced = false;
  ctx.onForce = () => { forced = true; };
  vm.runInContext(`renderPrecheckWarningDialog(${JSON.stringify(precheckResponse)}, onForce)`, ctx);
  assert.equal(forced, false);
  assert.equal(fields['#precheckWarningDialog'].opened, true);
  assert.match(fields['#precheckWarningSummary'].textContent, /磁盘可用空间不足/);

  const rows = fields['#precheckIssueRows'].children;
  assert.equal(rows.length, 2);
  assert.equal(rows[0].children[0].textContent, '磁盘空间 (Storage)');
  assert.equal(rows[0].children[1].textContent, '剩余 4.25 GB');
  assert.equal(rows[0].children[2].textContent, '≥ 10.0 GB');
  assert.equal(rows[0].children[3].textContent, '剩余空间低于 10 GB');

  assert.equal(rows[1].children[0].textContent, '/observation/cameras/head/color/compressed');
  assert.equal(rows[1].children[1].textContent, '偏移 4820 ms');
  assert.equal(rows[1].children[2].textContent, '墙钟同步');
  assert.equal(rows[1].children[3].textContent, '相机时钟偏移 4.8s');

  assert.equal(fields['#confirmForceStartBtn'].hidden, true);
  assert.equal(fields['#confirmForceStartBtn'].disabled, true);
});

test('[P2-1] WebSocket consumes recording_error and storage_alert with toast and dataset reload', async () => {
  const { ctx, sockets, toasts, apiCalls, getRefreshCount } = createHarness();
  vm.runInContext('connectWebSocket()', ctx);
  assert.equal(sockets.length, 1);

  sockets[0].onmessage({
    data: JSON.stringify({
      kind: 'recording_error',
      payload: { action: 'disk_auto_stopped', reason: '磁盘低于 5 GB，已紧急自动停止录制' },
    }),
  });
  await new Promise(r => setImmediate(r));
  assert.ok(toasts.some(t => t.isError && t.msg.includes('磁盘低于 5 GB')));
  assert.ok(getRefreshCount() >= 1);
  assert.ok(apiCalls.some(c => c.url.startsWith('/api/recordings?')));

  sockets[0].onmessage({
    data: JSON.stringify({
      kind: 'storage_alert',
      payload: { level: 'critical', reason: '磁盘空间严重告警' },
    }),
  });
  await new Promise(r => setImmediate(r));
  assert.ok(toasts.some(t => t.isError && t.msg.includes('磁盘空间严重告警')));
});

test('[P2-5] failed export entry is not active, uses 30s idle polling, and enables delete button', async () => {
  const failedBundle = {
    id: 'bundle:ep_failed',
    filename: 'ep_failed',
    format: 'CAPTURE_BUNDLE',
    export_state: 'error',
    export_error: '打包进程已退出，原始 MCAP 已保留',
    export_progress: { state: 'error', stage: '转换中断', percent: 0, error: '打包进程已退出，原始 MCAP 已保留' },
    is_current: false,
    size_human: '--',
    duration_human: '--',
    message_count: 0,
    topic_count: 0,
  };
  const { ctx, fields, apiCalls, timers } = createHarness({ files: [failedBundle] });
  vm.runInContext(`datasetFormat = 'bundle';`, ctx);
  await vm.runInContext('loadDatasets()', ctx);

  // Idle 30s polling (not permanent 2s busy polling!)
  const pollTimers = timers.filter(t => t.ms === 2000 || t.ms === 30000);
  assert.ok(pollTimers.length >= 1);
  assert.equal(pollTimers[pollTimers.length - 1].ms, 30000);

  // Status filter: belongs to 'error', NOT 'active'
  const activeFiltered = vm.runInContext(
    `filterAndSortDatasets([${JSON.stringify(failedBundle)}], { status: 'active' })`,
    ctx,
  );
  assert.equal(activeFiltered.length, 0);
  const errorFiltered = vm.runInContext(
    `filterAndSortDatasets([${JSON.stringify(failedBundle)}], { status: 'error' })`,
    ctx,
  );
  assert.equal(errorFiltered.length, 1);

  // Delete button is enabled and calls DELETE /api/recordings/bundle%3Aep_failed
  const row = fields['#datasetRows'].children[0];
  const actionButtons = row.children[9].children[0].children;
  const deleteBtn = actionButtons.find(b => b.textContent === '删除');
  assert.ok(deleteBtn);
  assert.equal(deleteBtn.disabled, false);

  await deleteBtn.onclick();
  assert.ok(apiCalls.some(c => c.url === '/api/recordings/bundle%3Aep_failed' && c.options?.method === 'DELETE'));
});
