const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
let JSDOM = null;
try { ({ JSDOM } = require('jsdom')); } catch (_) {}
if (!JSDOM) {
  test('platform frontend suite skipped when jsdom is not installed', { skip: 'jsdom not installed' }, () => {});
  return;
}
const PLATFORM_FIXTURE_HTML = "    <section class=\"page hidden\" id=\"uploads\">\n      <article class=\"panel\" id=\"platformPanel\">\n        <div class=\"panel-title\"><div><h2>平台连接与上传设置</h2><p>所有录制都会先保存到本机，再根据任务和自动上传设置上传到平台。</p></div><a class=\"platform-page-link\" href=\"#topics\">配置本地保存格式 →</a></div>\n        <div class=\"platform-connection-row\">\n          <p class=\"platform-connection-status\" id=\"platformConnection\" role=\"status\">正在读取连接…</p>\n          <button id=\"platformReconnect\" type=\"button\" hidden disabled>重新连接</button>\n        </div>\n        <div class=\"platform-master-control\">\n          <div><strong>平台上传总开关</strong><small>关闭时不扫描、不重试、不发送心跳；本地录制继续可用。</small></div>\n          <label class=\"toggle\"><input id=\"platformEnabled\" type=\"checkbox\"><span></span><b id=\"platformEnabledLabel\">启用上传</b></label>\n        </div>\n        <p id=\"platformReconnectHint\" class=\"form-help\" hidden>已保存连接信息。断网或服务重启后，可直接重新连接，无需再次粘贴链接。</p>\n        <p id=\"platformConnectMessage\" role=\"alert\"></p>\n        <details><summary>连接设置</summary>\n          <p>首次连接、更换平台或凭据失效时，在平台“数据源 → 机器人接入 → 接入详情”复制新的连接链接。</p>\n          <label>连接链接<input id=\"platformLink\" type=\"password\" autocomplete=\"off\" placeholder=\"粘贴连接链接\"></label>\n          <button class=\"primary\" id=\"platformConnect\" type=\"button\">连接</button>\n        </details>\n        <div class=\"form-grid\">\n          <label>搜索任务<input id=\"platformSearch\" type=\"search\" placeholder=\"任务名称或编号\"></label>\n          <label>项目<select id=\"platformProject\"><option value=\"\">全部项目</option></select></label>\n          <label>平台采集任务<select id=\"platformTasks\"><option value=\"\">请选择采集任务</option></select></label>\n        </div>\n        <div class=\"recording-actions\"><button id=\"platformRefresh\">刷新</button><button id=\"platformPrev\" disabled>上一页</button><span id=\"platformPage\"></span><button id=\"platformNext\" disabled>下一页</button></div>\n        <p id=\"platformDescription\"></p>\n        <div class=\"form-grid\">\n          <div>\n            <label class=\"toggle\"><input id=\"platformAuto\" type=\"checkbox\"><span></span>录制结束后自动上传</label>\n            <p class=\"form-help\">仅对已选择平台任务的录制生效。关闭后仍保存到本机，可在下方记录中手动上传。</p>\n          </div>\n        </div>\n        <div class=\"platform-format-row\">\n          <label>上传格式<select id=\"platformUploadFormat\"><option value=\"mcap\">MCAP · 内嵌图像</option><option value=\"mcap_mp4\">MCAP＋MP4＋MKV · 原始包</option><option value=\"lerobot\">LeRobot v3 · MP4＋Parquet</option><option value=\"both\">MCAP 与 LeRobot · 上传两份</option></select></label>\n          <p id=\"platformFormatHint\">与本地保存格式独立；录制开始后固定。平台保留所选原件。双份上传有独立进度；上传 LeRobot 时须在本地启用 LeRobot 保存。</p>\n        </div>\n        <p class=\"form-help\">任务选择自动保存，网页与手柄录制共用，重启后保留。左手柄 X 开始录制，Y 结束录制；未选择平台任务时直接保存到本机。</p>\n        <p id=\"platformMessage\" role=\"status\"></p><p id=\"platformActive\" role=\"status\"></p>\n      </article>\n      <article class=\"panel\"><div class=\"panel-title\"><div><h2>录制上传记录</h2><p>各段录制使用开始时固定的任务和上传格式。</p></div></div><div class=\"table-wrap\"><table><thead><tr><th>录制</th><th>固定任务</th><th>上传格式</th><th>上传</th><th>平台处理</th><th>质检</th><th>说明</th><th>操作</th></tr></thead><tbody id=\"platformRecordings\"></tbody></table></div></article>\n    </section>\n  <dialog id=\"platformHistoryDialog\">\n    <form id=\"platformHistoryForm\" method=\"dialog\" style=\"max-width:580px;\" onsubmit=\"event.preventDefault();\">\n      <div class=\"dialog-title\">\n        <div>\n          <h2>为历史录制选择任务</h2>\n          <p id=\"platformHistoryName\" style=\"font-family:ui-monospace,Consolas,monospace;color:var(--muted);word-break:break-all;\"></p>\n        </div>\n        <button class=\"dialog-close\" type=\"button\" id=\"platformHistoryTitleClose\" onclick=\"document.getElementById('platformHistoryDialog').close()\">×</button>\n      </div>\n      <div style=\"margin-top:16px;\">\n        <p id=\"platformHistoryFormat\" class=\"platform-format-badge\" style=\"display:inline-block;margin:0 0 12px;padding:3px 10px;background:var(--bg);border:1px solid var(--line);border-radius:4px;font-size:12px;color:var(--text);\"></p>\n        <div class=\"form-grid\">\n          <label>搜索任务\n            <input id=\"platformHistorySearch\" type=\"search\" placeholder=\"输入任务名称或编号搜索\">\n          </label>\n        </div>\n        <div style=\"margin-top:12px;\">\n          <label>目标采集任务\n            <select id=\"platformHistoryTask\">\n              <option value=\"\">为此录制选择任务</option>\n            </select>\n          </label>\n          <div style=\"display:flex;justify-content:space-between;align-items:center;margin-top:8px;\">\n            <span id=\"platformHistoryPage\" style=\"font-size:12px;color:var(--muted);\"></span>\n            <div style=\"display:flex;gap:6px;\">\n              <button type=\"button\" id=\"platformHistoryPrev\" class=\"btn-sm\">上一页</button>\n              <button type=\"button\" id=\"platformHistoryNext\" class=\"btn-sm\">下一页</button>\n            </div>\n          </div>\n        </div>\n        <p class=\"form-help\" style=\"margin-top:14px;\">选择本次上传的目标任务。已有上传记录和原任务归属保持不变。</p>\n        <div id=\"platformHistoryError\" class=\"dialog-error\" role=\"alert\" style=\"margin-top:10px;\"></div>\n      </div>\n      <div class=\"dialog-actions\">\n        <button type=\"button\" id=\"platformHistoryClose\">取消</button>\n        <button type=\"button\" id=\"platformHistoryUpload\" class=\"primary\" disabled>选择并上传</button>\n      </div>\n    </form>\n  </dialog>";
const withPlatformMarkup = html => html.includes('id="platformPanel"') ? html : html.replace('</body>', PLATFORM_FIXTURE_HTML + '\n</body>');


test('task selection, visible refresh, offline retention and history are explicit', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const dom = new JSDOM(withPlatformMarkup(fs.readFileSync(path.join(root, 'index.html'), 'utf8')), {
    url: 'http://robot.example/', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  const w = dom.window, doc = w.document;
  const requests = [], timers = new Map();
  const connection = { id: 'connection-a', platform_name: 'Platform', robot_name: 'Robot', verified: true };
  let offline = false, available = true, uploadEnabled = true;
  let savedSelection = { mode: 'local' }, uploadFormat = 'mcap';
  const task = { name: 'Task A', collection_task_id: 'A', project_name: 'Project', task_code: '0001', description: 'Collect A' };
  const originalSet = w.Storage.prototype.setItem;
  w.Storage.prototype.setItem = () => { throw new Error('secrets must not enter browser storage'); };
  w.setInterval = (fn, delay) => { timers.set(delay, fn); return delay; };
  w.clearInterval = delay => timers.delete(delay);
  w.HTMLDialogElement.prototype.close = function() { this.open = false; };
  w.HTMLDialogElement.prototype.showModal = function() { this.open = true; };
  w.fetch = async (url, options) => {
    requests.push({ url, options });
    const operation = url.replace('/api/platform/', '').split('?')[0];
    if (operation === 'tasks' && offline) throw new Error('offline');
    if (operation === 'preflight' && !available) return { ok: false, json: async () => ({ reason: '任务已关闭' }) };
    if (operation === 'upload-format') uploadFormat = JSON.parse(options.body).format;
    if (operation === 'enabled') uploadEnabled = JSON.parse(options.body).enabled;
    if (operation === 'selection') savedSelection = JSON.parse(options.body);
    const body = ['status','verify','connect','upload-format','enabled'].includes(operation) ? { connection, uploads_enabled: uploadEnabled, upload_format: uploadFormat, auto_upload: uploadEnabled, recent: null, recording_selection: uploadEnabled ? savedSelection : {mode:'local'}, local_format: 'both' }
      : operation === 'selection' ? { recording_selection: savedSelection }
      : operation === 'tasks' ? { items: available ? [task] : [], total: available ? 1 : 0, projects: [{ id: 'p', name: 'Project' }] }
      : operation === 'preflight' ? { task }
      : operation === 'recordings' ? { items: [], jobs: [] } : { ok: true };
    return { ok: true, json: async () => body };
  };
  const settle = () => new Promise(resolve => setTimeout(resolve, 15));
  try {
    w.eval(fs.readFileSync(path.join(root,'platform_panel.js'),'utf8'));
    await settle();
    assert.equal(requests.filter(r => r.url.startsWith('/api/platform/tasks')).length, 1);
    const enabled = doc.getElementById('platformEnabled');
    assert.equal(enabled.checked, true);
    enabled.checked = false; await enabled.onchange();
    const disabledRequests = requests.length;
    timers.get(5000)(); await settle();
    assert.equal(requests.length, disabledRequests);
    assert.match(doc.getElementById('platformRecordings').textContent, /总开关已关闭/);
    enabled.checked = true; await enabled.onchange();
    const format = doc.getElementById('platformUploadFormat');
    assert.equal(format.value, 'mcap');
    format.value = 'lerobot'; await format.onchange();
    assert.equal(uploadFormat, 'lerobot');
    assert.equal(format.value, 'lerobot');
    w.platformRecordingStatus({recording:true});
    assert.equal(format.disabled, true);
    w.platformRecordingStatus({recording:false});
    assert.equal(format.disabled, false);

    // Test format linkage with local recording format
    w.platformSyncLocalFormat('mcap');
    assert.equal(format.value, 'mcap');
    const lerobotOpt = [...format.options].find(o => o.value === 'lerobot');
    const mcapOpt = [...format.options].find(o => o.value === 'mcap');
    assert.equal(lerobotOpt.disabled, true);
    assert.equal(mcapOpt.disabled, false);

    w.platformSyncLocalFormat('lerobot');
    assert.equal(format.value, 'lerobot');
    assert.equal(mcapOpt.disabled, true);
    assert.equal(lerobotOpt.disabled, false);

    w.platformSyncLocalFormat('both');
    assert.equal(mcapOpt.disabled, false);
    assert.equal(lerobotOpt.disabled, false);

    assert.equal((await w.platformRecordingSelection()).mode, 'local');
    assert.equal(doc.getElementById('platformLocal'), null);

    doc.getElementById('platformTasks').value = 'A';
    doc.getElementById('platformTasks').onchange(); await settle();
    const selected = await w.platformRecordingSelection();
    assert.equal(selected.task_id, 'A'); assert.equal(selected.connection_id, 'connection-a');
    assert.equal((await w.platformRecordingSelection()).request_id, selected.request_id);
    assert.deepEqual(savedSelection, { mode: 'platform', connection_id: 'connection-a', task_id: 'A' });
    available = false; timers.get(30000)(); await settle();
    assert.equal(doc.getElementById('platformTasks').value, 'A');
    assert.match(doc.getElementById('platformMessage').textContent, /任务已关闭/);
    offline = true; timers.get(30000)(); await settle();
    assert.equal(doc.getElementById('platformTasks').value, 'A');
    assert.match(doc.getElementById('platformMessage').textContent, /任务置空/);
    const before = requests.length;
    Object.defineProperty(doc, 'hidden', { configurable: true, value: true });
    timers.get(30000)(); await settle(); assert.equal(requests.length, before);
    w.platformRecordingStatus({ recording: true, task_recording: { binding: { task } } });
    assert.equal(doc.getElementById('platformTasks').disabled, true);
    assert.match(doc.getElementById('platformActive').textContent, /Task A/);
    w.platformRecordingStatus({ recording: false }); w.platformRecordingStopped();
    doc.getElementById('platformTasks').value = ''; doc.getElementById('platformTasks').onchange();
    await settle();
    assert.equal((await w.platformRecordingSelection()).mode, 'local');
    assert.deepEqual(savedSelection, { mode: 'local' });
    offline = false; available = true;
    doc.getElementById('platformRefresh').onclick(); await settle();
    doc.getElementById('platformTasks').value = 'A';
    await doc.getElementById('platformTasks').onchange();
    await settle();
    assert.deepEqual(savedSelection, { mode: 'platform', connection_id: connection.id, task_id: 'A' });
    await w.platformUploadHistory('local-recording', 'offline.mcap');
    assert.equal(doc.getElementById('platformHistoryTask').value, '');
    await doc.getElementById('platformHistoryUpload').onclick();
    assert.match(doc.getElementById('platformHistoryError').textContent, /明确选择/);
    doc.getElementById('platformLink').value = 'http://platform/#robot-connect=secret';
    await doc.getElementById('platformConnect').onclick();
    assert.equal(doc.getElementById('platformLink').value, '');
    assert.equal(JSON.parse(requests.find(r => r.url.endsWith('/connect')).options.body).link, 'http://platform/#robot-connect=secret');
  } finally {
    w.Storage.prototype.setItem = originalSet; dom.window.close();
  }
});

test('saved selection is restored, rapid changes stay ordered, and failed saves block a mismatched browser start', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const dom = new JSDOM(withPlatformMarkup(fs.readFileSync(path.join(root, 'index.html'), 'utf8')), {
    url: 'http://robot.example/', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  const w = dom.window, doc = w.document;
  const connection = { id: 'connection-a', platform_name: 'Platform', robot_name: 'Robot', verified: true };
  const tasks = ['A', 'B'].map(id => ({ collection_task_id: id, name: id, project_name: 'Project', task_code: id }));
  let saved = { mode: 'platform', connection_id: connection.id, task_id: 'A' }, fail = false;
  const pending = [];
  w.setInterval = () => 1; w.clearInterval = () => {};
  w.fetch = async (url, options) => {
    const op = url.replace('/api/platform/', '').split('?')[0];
    const value = options.body ? JSON.parse(options.body) : null;
    if (op === 'selection') {
      if (fail) return { ok: false, json: async () => ({ reason: '任务验证失败' }) };
      await new Promise(resolve => pending.push(resolve));
      saved = value;
    }
    const body = ['status', 'verify'].includes(op) ? { connection, recording_selection: saved, local_format: 'both' }
      : op === 'tasks' ? { items: tasks, projects: [], total: 2 }
      : op === 'preflight' ? { task: tasks.find(task => task.collection_task_id === value.task_id) }
      : op === 'selection' ? { recording_selection: saved } : { items: [], jobs: [] };
    return { ok: true, json: async () => body };
  };
  const settle = () => new Promise(resolve => setTimeout(resolve, 15));
  try {
    w.eval(fs.readFileSync(path.join(root, 'platform_panel.js'), 'utf8'));
    assert.equal((await w.platformRecordingSelection()).task_id, 'A');
    assert.equal(doc.getElementById('platformTasks').value, 'A');
    doc.getElementById('platformTasks').value = 'B'; doc.getElementById('platformTasks').onchange();
    doc.getElementById('platformTasks').value = ''; doc.getElementById('platformTasks').onchange();
    let readDone = false;
    const read = w.platformRecordingSelection().then(value => { readDone = true; return value; });
    await settle();
    assert.equal(pending.length, 1); assert.equal(readDone, false);
    pending.shift()(); await settle();
    assert.equal(pending.length, 1); assert.equal(readDone, false);
    pending.shift()();
    assert.equal((await read).mode, 'local');
    assert.deepEqual(saved, { mode: 'local' });
    fail = true;
    doc.getElementById('platformTasks').value = 'A'; await doc.getElementById('platformTasks').onchange();
    await assert.rejects(w.platformRecordingSelection(), /任务验证失败/);
    assert.match(doc.getElementById('platformMessage').textContent, /手柄仍使用上次保存的设置/);
    assert.deepEqual(saved, { mode: 'local' });
  } finally { dom.window.close(); }
});

test('shared scheme details, pinned revision and independent receipt states remain visible', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const dom = new JSDOM(withPlatformMarkup(fs.readFileSync(path.join(root, 'index.html'), 'utf8')), {
    url: 'http://robot.example/', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  const w = dom.window, doc = w.document;
  const connection = { id: 'connection', platform_name: 'Platform', robot_name: 'Robot', verified: true };
  const task = { collection_task_id: 'A', name: '任务 A', task_code: 'A', project_name: 'Project', selectable: true,
    capture_plan: { revision: 1, scheme: { scheme_id: '视觉方案', version: 2 }, source_format: 'LEROBOT_V3', mapping_version: 3,
      output: { frequency_hz: 15, features: { 'observation.state': { shape: [21], required: true }, camera: { shape: [32, 32, 3], required: false } } } } };
  let saved = { mode: 'local' };
  const requests = [];
  w.setInterval = () => 1; w.clearInterval = () => {};
  w.fetch = async (url, options) => {
    const operation = url.split('/').pop().split('?')[0]; requests.push(operation);
    if (operation === 'selection') saved = JSON.parse(options.body);
    const body = ['status', 'verify'].includes(operation) ? { connection, recording_selection: saved }
      : operation === 'selection' ? { recording_selection: saved }
      : operation === 'preflight' ? { task }
      : operation === 'tasks' ? { items: [task, { ...task, collection_task_id: 'B', selectable: false, reason: 'CAPTURE_MAPPING_UNVERIFIED' }], projects: [], total: 2 }
      : operation === 'recordings' ? { items: [{ recording_id: 'r', path: '/data/synthetic.mcap', state: 'queued', binding: { task } }],
        jobs: [{ id: 'u', local_recording_id: 'r', server_state: 'COMMITTED', processing_state: 'READY', quality_state: 'PASS',
                 data_status: 'READABLE', annotation_status: 'NOT_CONFIGURED', training_status: 'NOT_READY' },
               { id: 'bundle', task_id: 'A', server_state: 'COMMITTED', processing_state: 'QC_FAILED',
                 quality_state: 'REJECT', state: 'quality_rejected' }] } : {};
    return { ok: true, json: async () => structuredClone(body) };
  };
  const settle = () => new Promise(resolve => setTimeout(resolve, 20));
  try {
    w.eval(fs.readFileSync(path.join(root, 'platform_panel.js'), 'utf8')); await settle();
    doc.getElementById('platformTasks').value = 'A'; await doc.getElementById('platformTasks').onchange();
    assert.match(doc.getElementById('platformDescription').textContent, /视觉方案 v2.*LEROBOT_V3.*映射 v3.*可选/);
    assert.equal((await w.platformRecordingSelection()).expected_plan_revision, 1);
    task.capture_plan.revision = 2;
    await doc.getElementById('platformRefresh').onclick(); await settle();
    assert.equal((await w.platformRecordingSelection()).expected_plan_revision, 1);
    assert.match(doc.getElementById('platformMessage').textContent, /修订已变化/);
    assert.equal([...doc.getElementById('platformTasks').options].find(o => o.value === 'B').disabled, true);
    assert.match(doc.getElementById('platformTasks').textContent, /CAPTURE_MAPPING_UNVERIFIED/);
    assert.match(doc.getElementById('platformRecordings').textContent, /数据：可读.*标注待配置.*训练交付：未就绪/);
    const bundle = doc.getElementById('platformRecordings').lastElementChild;
    assert.deepEqual([...bundle.cells].slice(3, 6).map(cell => cell.textContent),
      ['已上传', '录制已登记', '未通过']);
    await doc.getElementById('platformTasks').onchange();
    assert.equal((await w.platformRecordingSelection()).expected_plan_revision, 2);
    assert.equal(requests.some(op => op.includes('prepare')), false);
  } finally { w.close(); }
});

test('syncUploadFormatOptions updates backend even when select already defaults to mcap or after enabling uploads', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const dom = new JSDOM(withPlatformMarkup(fs.readFileSync(path.join(root, 'index.html'), 'utf8')), {
    url: 'http://robot.example/', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  const w = dom.window, doc = w.document;
  const connection = { id: 'connection-a', platform_name: 'Platform', robot_name: 'Robot', verified: true };
  let uploadEnabled = false, uploadFormat = 'lerobot';
  const uploadFormatPosts = [];
  w.setInterval = () => 1; w.clearInterval = () => {};
  w.HTMLDialogElement.prototype.close = function() { this.open = false; };
  w.HTMLDialogElement.prototype.showModal = function() { this.open = true; };
  w.fetch = async (url, options) => {
    const operation = url.replace('/api/platform/', '').split('?')[0];
    if (operation === 'enabled') uploadEnabled = JSON.parse(options.body).enabled;
    if (operation === 'upload-format') {
      uploadFormat = JSON.parse(options.body).format;
      uploadFormatPosts.push(uploadFormat);
    }
    const body = ['status', 'verify', 'connect', 'upload-format', 'enabled'].includes(operation)
      ? { connection, uploads_enabled: uploadEnabled, upload_format: uploadFormat, auto_upload: uploadEnabled, recent: null, recording_selection: { mode: 'local' }, local_format: 'mcap' }
      : { items: [], jobs: [], total: 0, projects: [] };
    return { ok: true, json: async () => body };
  };
  const settle = () => new Promise(resolve => setTimeout(resolve, 25));
  try {
    w.eval(fs.readFileSync(path.join(root, 'platform_panel.js'), 'utf8'));
    await settle();
    assert.equal(uploadFormatPosts.length, 0);
    assert.equal(doc.getElementById('platformUploadFormat').value, 'mcap');
    const enabled = doc.getElementById('platformEnabled');
    enabled.checked = true; await enabled.onchange();
    await settle();
    assert.deepEqual(uploadFormatPosts, ['mcap']);
    assert.equal(uploadFormat, 'mcap');
  } finally { dom.window.close(); }
});

async function recordingPage(t, local = false) {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const read = file => fs.readFileSync(path.join(root, file), 'utf8');
  const html = read('index.html');
  const dom = new JSDOM(local ? html : withPlatformMarkup(html), {
    url: 'http://robot.example/#topics', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  t.after(() => dom.window.close());
  const w = dom.window;
  const byId = id => w.document.getElementById(id);
  const responses = {
    '/api/platform/status': { uploads_enabled: false, recording_selection: { mode: 'local' } },
    '/api/recording/precheck': { ready: true },
    '/api/recording/start': { ok: true, recording: true, path: 'A.mcap' },
    '/api/recording/stop': { ok: true, recording: false, status: { messages: 42 } },
    '/api/status': { recording: { recording: false } },
  };
  w.setInterval = () => 1;
  let socket;
  w.WebSocket = class { constructor() { socket = this; this.readyState = 1; } };
  w.HTMLDialogElement.prototype.close = function() { this.open = false; };
  w.fetch = async (url, options) => ({
    ok: true, json: async () => typeof responses[url] === 'function' ? responses[url](options) : responses[url] || {},
  });
  w.eval(read(local ? 'storage_panel.js' : 'platform_panel.js'));
  await w.platformRecordingSelection();
  await w.eval(read('app.js'));
  const pushStatus = recording => {
    responses['/api/status'] = { recording };
    socket.onmessage({ data: JSON.stringify({ kind: 'status', payload: { recording } }) });
  };
  return { w, responses, byId, pushStatus, requestId: async () => (await w.platformRecordingSelection()).request_id };
}

test('a replayed start reports the previous capture and releases only its own request ID', async t => {
  const { responses, byId, requestId } = await recordingPage(t);
  const previous = await requestId();
  responses['/api/recording/start'] = { ok: true, replayed: true, recording: false, path: 'A.mcap' };
  responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
  await byId('startRecordingBtn').onclick();
  assert.doesNotMatch(byId('toast').textContent, /已开始/);
  assert.match(byId('toast').textContent, /已结束.*A\.mcap/);
  assert.match(byId('recordingMeta').textContent, /B\.mcap/);
  assert.equal(byId('stopRecordingBtn').disabled, false);
  assert.notEqual(await requestId(), previous);
});

test('a late replay cannot retire an ID issued while the start request was pending', async t => {
  const { w, responses, byId, requestId } = await recordingPage(t);
  const previous = await requestId();
  let sent, current;
  responses['/api/recording/start'] = async options => {
    sent = JSON.parse(options.body).selection.request_id;
    w.platformRecordingStopped();
    current = await requestId();
    return { ok: true, replayed: true, recording: false, path: 'A.mcap' };
  };
  await byId('startRecordingBtn').onclick();
  assert.equal(sent, previous);
  assert.notEqual(current, previous);
  assert.equal(await requestId(), current);
  assert.doesNotMatch(byId('toast').textContent, /已开始/);
});

test('a superseded stop only describes the previous capture and preserves the new request ID', async t => {
  const { responses, byId, requestId } = await recordingPage(t);
  const current = await requestId();
  responses['/api/recording/stop'].superseded = true;
  responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
  await byId('stopRecordingBtn').onclick();
  assert.match(byId('toast').textContent, /上一段.*42/);
  assert.equal(await requestId(), current);
  assert.match(byId('recordingMeta').textContent, /B\.mcap/);
  assert.equal(byId('stopRecordingBtn').disabled, false);
});

test('ordinary start and stop still announce success and reset the request ID on stop', async t => {
  const { responses, byId, requestId } = await recordingPage(t);
  const initial = await requestId();
  responses['/api/status'] = { recording: { recording: true, path: 'A.mcap' } };
  await byId('startRecordingBtn').onclick();
  assert.match(byId('toast').textContent, /已开始话题录制.*A\.mcap/);
  assert.equal(await requestId(), initial);
  assert.equal(byId('stopRecordingBtn').disabled, false);
  responses['/api/status'] = { recording: { recording: false } };
  await byId('stopRecordingBtn').onclick();
  assert.match(byId('toast').textContent, /话题录制已停止.*42/);
  assert.notEqual(await requestId(), initial);
  assert.equal(byId('stopRecordingBtn').disabled, true);
});

for (const scenario of ['default page', 'platform', 'platform double stop']) {
  test(`a late ordinary stop cannot override the next recording on the ${scenario}`, async t => {
    const local = scenario === 'default page';
    const { responses, byId, pushStatus, requestId } = await recordingPage(t, local);
    const start = byId('startRecordingBtn'), stop = byId('stopRecordingBtn');
    const settle = () => new Promise(resolve => setImmediate(resolve));
    let oldId;
    const accepted = responses['/api/recording/start'];
    responses['/api/recording/start'] = options => {
      oldId = JSON.parse(options.body).selection.request_id;
      return accepted;
    };
    responses['/api/status'] = { recording: { recording: true, path: 'A.mcap' } };
    start.click();
    await settle();
    assert.equal(stop.disabled, false);
    const ordinary = responses['/api/recording/stop'];
    let release;
    responses['/api/recording/stop'] = () => new Promise(resolve => { release = () => resolve(ordinary); });
    stop.click();
    await settle();
    if (scenario === 'platform double stop') {
      responses['/api/recording/stop'] = ordinary;
      responses['/api/status'] = { recording: { recording: false } };
      stop.click();
      await settle();
    } else {
      pushStatus({ recording: false });
    }
    assert.equal(start.disabled, false);
    let sent;
    responses['/api/recording/start'] = options => {
      sent = JSON.parse(options.body).selection.request_id;
      return { ok: true, recording: true, path: 'B.mcap' };
    };
    responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
    start.click();
    await settle();
    assert.match(byId('toast').textContent, /已开始.*B\.mcap/);
    release();
    await settle();
    assert.match(oldId, /^[a-f0-9]{32}$/);
    assert.match(sent, /^[a-f0-9]{32}$/);
    assert.notEqual(sent, oldId);
    if (!local) assert.equal(await requestId(), sent);
    assert.doesNotMatch(byId('toast').textContent, /^话题录制已停止/);
    assert.match(byId('recordingMeta').textContent, /B\.mcap/);
    assert.equal(stop.disabled, false);
  });
}

test('a new live status takes precedence over a delayed ordinary stop from this page', async t => {
  const { responses, byId, pushStatus } = await recordingPage(t, true);
  pushStatus({ recording: true, path: 'A.mcap' });
  const ordinary = responses['/api/recording/stop'];
  responses['/api/recording/stop'] = () => {
    pushStatus({ recording: true, path: 'B.mcap' });
    return ordinary;
  };
  await byId('stopRecordingBtn').onclick();
  assert.match(byId('toast').textContent, /上一段.*42/);
  assert.match(byId('recordingMeta').textContent, /B\.mcap/);
  assert.equal(byId('stopRecordingBtn').disabled, false);
});

test('a successful stop retires its request ID before an offline status refresh', async t => {
  const { w, responses, byId, pushStatus, requestId } = await recordingPage(t);
  const first = await requestId();
  responses['/api/status'] = { recording: { recording: true, path: 'A.mcap' } };
  await byId('startRecordingBtn').onclick();
  assert.equal(byId('stopRecordingBtn').disabled, false);
  const fetch = w.fetch;
  let cachedDuringRefresh;
  w.fetch = async (url, options) => {
    if (url === '/api/status') {
      cachedDuringRefresh = w.platformRecordingRequestId();
      throw new TypeError('offline');
    }
    return fetch(url, options);
  };
  await byId('stopRecordingBtn').onclick();
  w.fetch = fetch;
  pushStatus({ recording: false });
  assert.equal(byId('startRecordingBtn').disabled, false);
  let next;
  responses['/api/recording/start'] = options => {
    next = JSON.parse(options.body).selection.request_id;
    return { ok: true, recording: true, path: 'B.mcap' };
  };
  responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
  await byId('startRecordingBtn').onclick();
  assert.match(next, /^[a-f0-9]{32}$/);
  assert.notEqual(next, first);
  assert.equal(cachedDuringRefresh, null);
  assert.equal(await requestId(), next);
});

test('an ordinary stop only retires the ID captured before the request', async t => {
  const { w, responses, byId, pushStatus, requestId } = await recordingPage(t);
  pushStatus({ recording: true, path: 'A.mcap' });
  const ordinary = responses['/api/recording/stop'];
  let replacement;
  responses['/api/recording/stop'] = async () => {
    w.platformRecordingStopped();
    replacement = await requestId();
    return ordinary;
  };
  responses['/api/status'] = { recording: { recording: false } };
  await byId('stopRecordingBtn').onclick();
  assert.equal(await requestId(), replacement);
});

for (const stop of ['external', 'this page', 'no stop']) {
  test(`local in-flight start IDs follow the capture lifetime (stop: ${stop})`, async t => {
    const { responses, byId, pushStatus } = await recordingPage(t, true);
    const start = byId('startRecordingBtn');
    const ids = [];
    let release;
    const next = stop === 'no stop' ? 'A.mcap' : 'B.mcap';
    responses['/api/recording/start'] = options => {
      ids.push(JSON.parse(options.body).selection.request_id);
      if (ids.length === 1) {
        return new Promise(resolve => { release = () => resolve({ ok: true, recording: true, path: 'A.mcap' }); });
      }
      return { ok: true, recording: true, path: next };
    };
    const pending = start.onclick();
    await new Promise(resolve => setImmediate(resolve));
    if (stop !== 'no stop') {
      pushStatus({ recording: true, path: 'A.mcap' });
      if (stop === 'this page') {
        responses['/api/status'] = { recording: { recording: false } };
        await byId('stopRecordingBtn').onclick();
      }
    }
    pushStatus({ recording: false });
    assert.equal(start.disabled, false);
    responses['/api/status'] = { recording: { recording: true, path: next } };
    await start.onclick();
    const currentMessage = byId('toast').textContent;
    release();
    await pending;
    assert.equal(ids.length, 2);
    assert.match(ids[0], /^[a-f0-9]{32}$/);
    assert.equal(ids[0] === ids[1], stop === 'no stop');
    assert.ok(currentMessage.includes(next));
    assert.equal(byId('toast').textContent, currentMessage);
  });
}

for (const pending of [true, false]) {
  test(`external stop retires the platform request ID (start reply pending: ${pending})`, async t => {
    const { w, responses, byId, pushStatus, requestId } = await recordingPage(t);
    const first = await requestId();
    const accepted = responses['/api/recording/start'];
    let release;
    if (pending) {
      responses['/api/recording/start'] = () => new Promise(resolve => { release = () => resolve(accepted); });
    }
    responses['/api/status'] = { recording: { recording: true, path: 'A.mcap', task_recording: { request_id: first } } };
    const starting = byId('startRecordingBtn').onclick();
    if (pending) {
      await new Promise(resolve => setImmediate(resolve));
      pushStatus({ recording: true, path: 'A.mcap' });
    } else {
      await starting;
    }
    pushStatus({ recording: false });
    assert.equal(w.platformRecordingRequestId(), null);
    let next;
    responses['/api/recording/start'] = options => {
      next = JSON.parse(options.body).selection.request_id;
      return { ok: true, recording: true, path: 'B.mcap' };
    };
    responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
    await byId('startRecordingBtn').onclick();
    if (pending) { release(); await starting; }
    assert.match(next, /^[a-f0-9]{32}$/);
    assert.notEqual(next, first);
    assert.equal(await requestId(), next);
    assert.match(byId('toast').textContent, /已开始.*B\.mcap/);
  });
}

test('repeated active status followed by idle cannot retire a replacement platform ID', async t => {
  const { w, pushStatus, requestId } = await recordingPage(t);
  const first = await requestId();
  pushStatus({ recording: true, path: 'A.mcap' });
  w.platformRecordingStopped(first);
  const replacement = await requestId();
  pushStatus({ recording: true, path: 'A.mcap' });
  pushStatus({ recording: false });
  assert.equal(await requestId(), replacement);
  pushStatus({ recording: true, task_recording: { request_id: 'external' } });
  pushStatus({ recording: false });
  assert.equal(await requestId(), replacement);
});

for (const local of [true, false]) {
  for (const firstReply of ['lost', 'ok', 'both lost']) {
    test(`overlapping start replies share the result (local=${local}, first reply=${firstReply})`, async t => {
      const { responses, byId } = await recordingPage(t, local);
      const ids = [], reply = [];
      responses['/api/recording/start'] = options => {
        ids.push(JSON.parse(options.body).selection.request_id);
        return new Promise((resolve, reject) => {
          reply.push(ok => ok ? resolve({ ok: true, recording: true, path: 'clip.mcap' }) : reject(Error('offline')));
        });
      };
      const start = byId('startRecordingBtn'), stop = byId('stopRecordingBtn');
      const original = start.onclick();
      await new Promise(resolve => setImmediate(resolve));
      const retry = start.onclick();
      await new Promise(resolve => setImmediate(resolve));
      assert.equal(ids.length, 2);
      assert.equal(ids[0], ids[1]);
      responses['/api/status'] = { recording: { recording: true, path: 'clip.mcap' } };
      reply[1](firstReply === 'ok');
      await retry;
      if (firstReply !== 'ok') assert.doesNotMatch(byId('toast').textContent, /启动录制失败/);
      reply[0](firstReply === 'lost');
      await original;
      if (firstReply === 'both lost') {
        assert.match(byId('toast').textContent, /启动录制失败/);
      } else {
        assert.equal(stop.disabled, false);
        assert.equal(start.disabled, true);
        assert.match(byId('toast').textContent, /已开始.*clip\.mcap/);
      }
    });
  }
}

for (const order of ['ended last', 'ended first', 'refresh recovers']) {
  test(`same-ID confirmations reconcile recording status: ${order}`, async t => {
    const { responses, byId } = await recordingPage(t, true);
    const ids = [], replies = [];
    responses['/api/recording/start'] = options => {
      ids.push(JSON.parse(options.body).selection.request_id);
      return new Promise(resolve => replies.push(ended => resolve({
        ok: true, recording: !ended, replayed: ended, path: 'clip.mcap',
      })));
    };
    const start = byId('startRecordingBtn'), stop = byId('stopRecordingBtn');
    const first = start.onclick();
    await new Promise(resolve => setImmediate(resolve));
    const second = start.onclick();
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(ids.length, 2);
    assert.equal(ids[0], ids[1]);
    if (order === 'refresh recovers') responses['/api/status'] = () => { throw Error('offline'); };
    replies[0](order === 'ended first');
    await first;
    if (order === 'refresh recovers') {
      responses['/api/status'] = { recording: { recording: true, path: 'clip.mcap' } };
    }
    replies[1](order === 'ended last');
    await second;
    if (order === 'refresh recovers') {
      assert.equal(stop.disabled, false);
      assert.equal(start.disabled, true);
      assert.match(byId('toast').textContent, /已开始.*clip\.mcap/);
    } else {
      assert.match(byId('toast').textContent, /已结束.*clip\.mcap/);
      assert.equal(start.disabled, false);
    }
  });
}

for (const local of [true, false]) {
  test(`a confirmed start followed by idle allows a fresh ID while a retry waits (local=${local})`, async t => {
    const { byId, responses } = await recordingPage(t, local);
    const start = byId('startRecordingBtn'), ids = [], reply = [];
    responses['/api/recording/start'] = options => {
      ids.push(JSON.parse(options.body).selection.request_id);
      return new Promise(resolve => reply.push(path => resolve({ ok: true, recording: true, path })));
    };
    const tick = () => new Promise(resolve => setImmediate(resolve));
    const first = start.onclick();
    await tick();
    const retry = start.onclick();
    await tick();
    assert.equal(ids[0], ids[1]);
    // The capture was closed by another operator before the first status read.
    responses['/api/status'] = { recording: { recording: false } };
    reply[0]('A.mcap');
    await first;
    assert.equal(start.disabled, false);
    const next = start.onclick();
    await tick();
    assert.equal(ids.length, 3);
    assert.notEqual(ids[0], ids[2]);
    responses['/api/status'] = { recording: { recording: true, path: 'B.mcap' } };
    reply[2]('B.mcap');
    await next;
    reply[1]('A.mcap');
    await retry;
    assert.match(byId('toast').textContent, /已开始.*B\.mcap/);
    assert.equal(byId('stopRecordingBtn').disabled, false);
  });
}
