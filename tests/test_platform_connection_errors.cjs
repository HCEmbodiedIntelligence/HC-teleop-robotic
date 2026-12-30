const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
let JSDOM = null;
try { ({ JSDOM } = require('jsdom')); } catch (_) {}
if (!JSDOM) {
  test('platform connection errors suite skipped when jsdom is not installed', { skip: 'jsdom not installed' }, () => {});
  return;
}
const PLATFORM_FIXTURE_HTML = "    <section class=\"page hidden\" id=\"uploads\">\n      <article class=\"panel\" id=\"platformPanel\">\n        <div class=\"panel-title\"><div><h2>平台连接与上传设置</h2><p>所有录制都会先保存到本机，再根据任务和自动上传设置上传到平台。</p></div><a class=\"platform-page-link\" href=\"#topics\">配置本地保存格式 →</a></div>\n        <div class=\"platform-connection-row\">\n          <p class=\"platform-connection-status\" id=\"platformConnection\" role=\"status\">正在读取连接…</p>\n          <button id=\"platformReconnect\" type=\"button\" hidden disabled>重新连接</button>\n        </div>\n        <div class=\"platform-master-control\">\n          <div><strong>平台上传总开关</strong><small>关闭时不扫描、不重试、不发送心跳；本地录制继续可用。</small></div>\n          <label class=\"toggle\"><input id=\"platformEnabled\" type=\"checkbox\"><span></span><b id=\"platformEnabledLabel\">启用上传</b></label>\n        </div>\n        <p id=\"platformReconnectHint\" class=\"form-help\" hidden>已保存连接信息。断网或服务重启后，可直接重新连接，无需再次粘贴链接。</p>\n        <p id=\"platformConnectMessage\" role=\"alert\"></p>\n        <details><summary>连接设置</summary>\n          <p>首次连接、更换平台或凭据失效时，在平台“数据源 → 机器人接入 → 接入详情”复制新的连接链接。</p>\n          <label>连接链接<input id=\"platformLink\" type=\"password\" autocomplete=\"off\" placeholder=\"粘贴连接链接\"></label>\n          <button class=\"primary\" id=\"platformConnect\" type=\"button\">连接</button>\n        </details>\n        <div class=\"form-grid\">\n          <label>搜索任务<input id=\"platformSearch\" type=\"search\" placeholder=\"任务名称或编号\"></label>\n          <label>项目<select id=\"platformProject\"><option value=\"\">全部项目</option></select></label>\n          <label>平台采集任务<select id=\"platformTasks\"><option value=\"\">请选择采集任务</option></select></label>\n        </div>\n        <div class=\"recording-actions\"><button id=\"platformRefresh\">刷新</button><button id=\"platformPrev\" disabled>上一页</button><span id=\"platformPage\"></span><button id=\"platformNext\" disabled>下一页</button></div>\n        <p id=\"platformDescription\"></p>\n        <div class=\"form-grid\">\n          <div>\n            <label class=\"toggle\"><input id=\"platformAuto\" type=\"checkbox\"><span></span>录制结束后自动上传</label>\n            <p class=\"form-help\">仅对已选择平台任务的录制生效。关闭后仍保存到本机，可在下方记录中手动上传。</p>\n          </div>\n        </div>\n        <div class=\"platform-format-row\">\n          <label>上传格式<select id=\"platformUploadFormat\"><option value=\"mcap\">MCAP · 内嵌图像</option><option value=\"mcap_mp4\">MCAP＋MP4＋MKV · 原始包</option><option value=\"lerobot\">LeRobot v3 · MP4＋Parquet</option><option value=\"both\">MCAP 与 LeRobot · 上传两份</option></select></label>\n          <p id=\"platformFormatHint\">与本地保存格式独立；录制开始后固定。平台保留所选原件。双份上传有独立进度；上传 LeRobot 时须在本地启用 LeRobot 保存。</p>\n        </div>\n        <p class=\"form-help\">任务选择自动保存，网页与手柄录制共用，重启后保留。左手柄 X 开始录制，Y 结束录制；未选择平台任务时直接保存到本机。</p>\n        <p id=\"platformMessage\" role=\"status\"></p><p id=\"platformActive\" role=\"status\"></p>\n      </article>\n      <article class=\"panel\"><div class=\"panel-title\"><div><h2>录制上传记录</h2><p>各段录制使用开始时固定的任务和上传格式。</p></div></div><div class=\"table-wrap\"><table><thead><tr><th>录制</th><th>固定任务</th><th>上传格式</th><th>上传</th><th>平台处理</th><th>质检</th><th>说明</th><th>操作</th></tr></thead><tbody id=\"platformRecordings\"></tbody></table></div></article>\n    </section>\n  <dialog id=\"platformHistoryDialog\">\n    <form id=\"platformHistoryForm\" method=\"dialog\" style=\"max-width:580px;\" onsubmit=\"event.preventDefault();\">\n      <div class=\"dialog-title\">\n        <div>\n          <h2>为历史录制选择任务</h2>\n          <p id=\"platformHistoryName\" style=\"font-family:ui-monospace,Consolas,monospace;color:var(--muted);word-break:break-all;\"></p>\n        </div>\n        <button class=\"dialog-close\" type=\"button\" id=\"platformHistoryTitleClose\" onclick=\"document.getElementById('platformHistoryDialog').close()\">×</button>\n      </div>\n      <div style=\"margin-top:16px;\">\n        <p id=\"platformHistoryFormat\" class=\"platform-format-badge\" style=\"display:inline-block;margin:0 0 12px;padding:3px 10px;background:var(--bg);border:1px solid var(--line);border-radius:4px;font-size:12px;color:var(--text);\"></p>\n        <div class=\"form-grid\">\n          <label>搜索任务\n            <input id=\"platformHistorySearch\" type=\"search\" placeholder=\"输入任务名称或编号搜索\">\n          </label>\n        </div>\n        <div style=\"margin-top:12px;\">\n          <label>目标采集任务\n            <select id=\"platformHistoryTask\">\n              <option value=\"\">为此录制选择任务</option>\n            </select>\n          </label>\n          <div style=\"display:flex;justify-content:space-between;align-items:center;margin-top:8px;\">\n            <span id=\"platformHistoryPage\" style=\"font-size:12px;color:var(--muted);\"></span>\n            <div style=\"display:flex;gap:6px;\">\n              <button type=\"button\" id=\"platformHistoryPrev\" class=\"btn-sm\">上一页</button>\n              <button type=\"button\" id=\"platformHistoryNext\" class=\"btn-sm\">下一页</button>\n            </div>\n          </div>\n        </div>\n        <p class=\"form-help\" style=\"margin-top:14px;\">选择本次上传的目标任务。已有上传记录和原任务归属保持不变。</p>\n        <div id=\"platformHistoryError\" class=\"dialog-error\" role=\"alert\" style=\"margin-top:10px;\"></div>\n      </div>\n      <div class=\"dialog-actions\">\n        <button type=\"button\" id=\"platformHistoryClose\">取消</button>\n        <button type=\"button\" id=\"platformHistoryUpload\" class=\"primary\" disabled>选择并上传</button>\n      </div>\n    </form>\n  </dialog>";
const withPlatformMarkup = html => html.includes('id="platformPanel"') ? html : html.replace('</body>', PLATFORM_FIXTURE_HTML + '\n</body>');


const root = path.resolve(__dirname, '../middleware/core/static');
const settle = () => new Promise(resolve => setTimeout(resolve, 10));

function page() {
  const dom = new JSDOM(withPlatformMarkup(fs.readFileSync(path.join(root, 'index.html'), 'utf8')), {
    url: 'http://robot.example/', runScripts: 'outside-only', pretendToBeVisual: true,
  });
  const w = dom.window, doc = w.document, timers = new Map(), timeouts = new Map();
  let nextTimeout = 0;
  const connection = { id: 'original', robot_name: 'Robot', platform_name: 'Platform', verified: true };
  const control = { connect: null, verify: null };
  w.HTMLDialogElement.prototype.close = function () { this.removeAttribute('open'); };
  w.setInterval = (fn, delay) => { timers.set(delay, fn); return delay; };
  w.clearInterval = delay => timers.delete(delay);
  w.setTimeout = (fn, delay) => { const id = ++nextTimeout; timeouts.set(id, { fn, delay }); return id; };
  w.clearTimeout = id => timeouts.delete(id);
  w.fetch = async (url, options) => {
    const op = url.replace('/api/platform/', '').split('?')[0];
    if (control[op]) return control[op](options);
    const body = ['status', 'verify', 'connect'].includes(op)
      ? { connection, recording_selection: { mode: 'local' } }
      : op === 'tasks' ? { items: [], total: 0, projects: [] } : { items: [], jobs: [] };
    return { ok: true, status: 200, json: async () => body };
  };
  return { dom, w, doc, timers, timeouts, control, start: () => w.eval(fs.readFileSync(path.join(root, 'platform_panel.js'), 'utf8')) };
}

for (const failure of [
  { code: 'NETWORK_TIMEOUT', reason: '连接平台超时，请检查网络', retryable: true },
  { code: 'NETWORK_DNS_FAILED', reason: '无法解析平台域名', retryable: true },
  { code: 'CONNECTION_TICKET_EXPIRED', reason: '连接链接已过期，请重新生成', retryable: false },
  { code: 'CONNECTION_TICKET_USED', reason: '连接链接已被使用，请重新生成', retryable: false },
  { code: 'ROBOT_CREDENTIAL_REVOKED', reason: '上传凭据已撤销，请使用新连接链接', retryable: false },
]) {
  test(`${failure.code} remains visible through background refresh and clears on success`, async () => {
    const p = page();
    try {
      p.start(); await p.w.platformRecordingSelection();
      p.control.connect = async () => ({ ok: false, status: 409, json: async () => failure });
      p.doc.getElementById('platformLink').value = 'http://platform/#robot-connect=secret';
      await p.doc.getElementById('platformConnect').onclick();
      const notice = p.doc.getElementById('platformConnectMessage');
      assert.ok(notice.textContent.includes(failure.reason));
      assert.ok(notice.textContent.includes(failure.code));
      assert.equal(notice.textContent.includes('同一链接重试'), failure.retryable);
      assert.match(notice.textContent, /原连接设置已保留/);
      assert.equal(p.doc.getElementById('platformLink').value, '');
      assert.ok(!notice.textContent.includes('secret'));
      const visible = notice.textContent;
      p.timers.get(30000)(); await settle();
      assert.equal(notice.textContent, visible);
      p.control.connect = null;
      await p.doc.getElementById('platformConnect').onclick();
      assert.match(notice.textContent, /连接成功/);
      assert.equal(notice.classList.contains('error'), false);
    } finally { p.dom.window.close(); }
  });
}

test('browser network failure and non-JSON server response have readable messages', async () => {
  const p = page();
  try {
    p.start(); await p.w.platformRecordingSelection();
    p.control.connect = async () => { throw new TypeError('Failed to fetch'); };
    await p.doc.getElementById('platformConnect').onclick();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /浏览器无法连接采集端/);
    p.control.connect = async () => ({ ok: false, status: 502, json: async () => { throw new SyntaxError('<html>private response</html>'); } });
    await p.doc.getElementById('platformConnect').onclick();
    const text = p.doc.getElementById('platformConnectMessage').textContent;
    assert.match(text, /采集端返回了无效响应（HTTP 502）/);
    assert.ok(!text.includes('private response'));
  } finally { p.dom.window.close(); }
});

test('revoked saved connection is visible on page load', async () => {
  const p = page();
  try {
    p.control.verify = async () => ({ ok: false, status: 409,
      json: async () => ({ code: 'ROBOT_CREDENTIAL_REVOKED', reason: '上传凭据已撤销，请重新生成连接链接' }) });
    p.start(); await p.w.platformRecordingSelection();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /当前连接验证失败.*上传凭据已撤销/);
    assert.match(p.doc.getElementById('platformConnection').textContent, /连接未恢复/);
    assert.equal(p.doc.getElementById('platformReconnect').hidden, false);
  } finally { p.dom.window.close(); }
});

test('saved connection recovers without a link and keeps a task selected during reconnect', async () => {
  const p = page();
  try {
    p.control.verify = async () => ({ ok: false, status: 409,
      json: async () => ({ code: 'NETWORK_TIMEOUT', reason: '连接平台超时', retryable: true }) });
    p.start(); await p.w.platformRecordingSelection();
    const button = p.doc.getElementById('platformReconnect');
    assert.equal(button.hidden, false);
    assert.equal(button.disabled, false);
    assert.equal(button.closest('details'), null);
    assert.match(p.doc.getElementById('platformConnection').textContent, /连接未恢复/);
    await button.onclick();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /网络恢复后.*无需重新粘贴链接/);
    assert.equal(button.disabled, false);

    let finish, calls = 0;
    p.control.connect = () => { throw new Error('Reconnect must not redeem a ticket'); };
    p.control.verify = options => {
      calls++;
      assert.equal(options.method, 'POST');
      assert.deepEqual(JSON.parse(options.body), {});
      return new Promise(resolve => { finish = resolve; });
    };
    const pending = button.onclick(); await settle();
    assert.equal(button.disabled, true);
    assert.equal(p.doc.getElementById('platformConnect').disabled, true);
    assert.match(button.textContent, /正在重新连接/);
    p.w.platformRecordingStatus({ recording: false });
    assert.equal(button.disabled, true);
    await button.onclick();
    await p.doc.getElementById('platformConnect').onclick();
    assert.equal(calls, 1);
    const chosen = { mode: 'platform', connection_id: 'original', task_id: 'keep-task', expected_plan_revision: 3 };
    p.w.platformRecordingStatus({ recording: true, recording_selection: chosen });
    const before = await p.w.platformRecordingSelection();
    finish({ ok: true, status: 200, json: async () => ({
      connection: { id: 'original', robot_name: 'Robot', platform_name: 'Platform', verified: true },
      recording_selection: { mode: 'local' },
    }) });
    await pending;
    assert.deepEqual(await p.w.platformRecordingSelection(), before);
    assert.equal(p.doc.getElementById('platformTasks').value, 'keep-task');
    assert.equal(p.doc.getElementById('platformTasks').disabled, true);
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /重新连接成功/);
    assert.equal(p.doc.getElementById('platformConnectMessage').classList.contains('error'), false);
    assert.match(p.doc.getElementById('platformConnection').textContent, /已连接/);
    assert.equal(button.disabled, false);
    assert.equal(p.doc.getElementById('platformLink').value, '');
  } finally { p.dom.window.close(); }
});

test('first-time connection keeps the link entry and hides reconnect', async () => {
  const p = page();
  try {
    p.control.status = async () => ({ ok: true, status: 200,
      json: async () => ({ connection: null, recording_selection: { mode: 'local' } }) });
    let calls = 0;
    p.control.verify = () => { calls++; throw new Error('No saved connection'); };
    p.start(); await p.w.platformRecordingSelection();
    const button = p.doc.getElementById('platformReconnect');
    assert.equal(button.hidden, true);
    assert.equal(button.disabled, true);
    assert.equal(p.doc.getElementById('platformReconnectHint').hidden, true);
    assert.equal(p.doc.getElementById('platformConnect').disabled, false);
    await button.onclick();
    assert.equal(calls, 0);
  } finally { p.dom.window.close(); }
});

test('revoked credentials remain saved and explain why reconnect needs a new link', async () => {
  const p = page();
  try {
    p.start(); await p.w.platformRecordingSelection();
    p.control.verify = async () => ({ ok: false, status: 409,
      json: async () => ({ code: 'ROBOT_CREDENTIAL_REVOKED', reason: '上传凭据已撤销，请使用新连接链接', retryable: false }) });
    const button = p.doc.getElementById('platformReconnect');
    await button.onclick();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /已撤销.*新连接链接.*连接信息仍保留/);
    assert.doesNotMatch(p.doc.getElementById('platformConnectMessage').textContent, /无需重新粘贴链接/);
    assert.match(p.doc.getElementById('platformConnection').textContent, /Robot.*连接未恢复/);
    assert.equal(button.disabled, false);
    assert.equal(button.hidden, false);
  } finally { p.dom.window.close(); }
});

test('a timed-out reconnect releases both buttons and can be retried', async () => {
  const p = page();
  try {
    p.start(); await p.w.platformRecordingSelection();
    p.control.verify = options => new Promise((resolve, reject) => {
      options.signal.addEventListener('abort', () => reject(new p.w.DOMException('aborted', 'AbortError')));
    });
    const button = p.doc.getElementById('platformReconnect');
    const pending = button.onclick(); await settle();
    [...p.timeouts.values()].find(timer => timer.delay === 20000).fn();
    await pending;
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /请求超时.*20 秒/);
    assert.equal(button.disabled, false);
    assert.equal(p.doc.getElementById('platformConnect').disabled, false);
    assert.equal(p.timeouts.size, 0);
    p.control.verify = null;
    await button.onclick();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /重新连接成功/);
  } finally { p.dom.window.close(); }
});

test('recording updates cannot re-enable or duplicate a pending connection', async () => {
  const p = page();
  try {
    p.start(); await p.w.platformRecordingSelection();
    let finish, calls = 0;
    p.control.connect = () => { calls++; return new Promise(resolve => { finish = resolve; }); };
    const button = p.doc.getElementById('platformConnect');
    const pending = button.onclick(); await settle();
    p.w.platformRecordingStatus({ recording: false });
    assert.equal(button.disabled, true);
    await button.onclick();
    assert.equal(calls, 1);
    finish({ ok: false, status: 409, json: async () => ({ code: 'NETWORK_TIMEOUT', reason: '连接平台超时', retryable: true }) });
    await pending;
    assert.equal(button.disabled, false);
  } finally { p.dom.window.close(); }
});

for (const stage of ['headers', 'body']) {
  test(`a stalled ${stage} response times out, releases the connect button and allows retry`, async () => {
    const p = page();
    try {
      p.start(); await p.w.platformRecordingSelection();
      p.control.connect = options => {
        const stalled = new Promise((resolve, reject) => {
          options.signal.addEventListener('abort', () => reject(new p.w.DOMException('aborted', 'AbortError')));
        });
        return stage === 'headers' ? stalled : { ok: true, status: 200, json: () => stalled };
      };
      const button = p.doc.getElementById('platformConnect');
      const pending = button.onclick(); await settle();
      assert.equal(button.disabled, true);
      const deadline = [...p.timeouts.values()].find(timer => timer.delay === 20000);
      assert.ok(deadline);
      deadline.fn();
      await pending;
      assert.match(p.doc.getElementById('platformConnectMessage').textContent, /请求超时.*20 秒/);
      assert.equal(button.disabled, false);
      assert.equal(p.timeouts.size, 0);
      p.control.connect = null;
      await button.onclick();
      assert.match(p.doc.getElementById('platformConnectMessage').textContent, /连接成功/);
    } finally { p.dom.window.close(); }
  });
}

test('unavailable connection service is shown beside the connection button on page load', async () => {
  const p = page();
  try {
    p.control.status = async () => ({ ok: false, status: 503, json: async () => ({
      code: 'PLATFORM_UNAVAILABLE', reason: '平台连接服务未启动，请重启采集端服务', retryable: true,
    }) });
    p.start(); await p.w.platformRecordingSelection();
    assert.match(p.doc.getElementById('platformConnectMessage').textContent, /重启采集端服务/);
    assert.equal(p.doc.getElementById('platformConnection').textContent, '平台连接状态读取失败');
    assert.equal(p.timeouts.size, 0);
  } finally { p.dom.window.close(); }
});

for (const phase of ['status', 'verify']) {
  for (const failed of [false, true]) {
    test(`late initial ${phase} ${failed ? 'failure' : 'success'} cannot overwrite a new connection`, async () => {
      const p = page();
      try {
        let finish;
        p.control[phase] = () => new Promise(resolve => { finish = resolve; });
        p.start(); await settle();
        assert.ok(finish);
        p.control.connect = async () => ({ ok: true, status: 200, json: async () => ({
          connection: { id:'replacement', robot_name:'Current Robot', platform_name:'Platform', verified:true },
          recording_selection: { mode:'local' },
        }) });
        await p.doc.getElementById('platformConnect').onclick();
        finish({ ok:!failed, status:failed ? 401 : 200, json:async () => failed
          ? { code:'ROBOT_CREDENTIAL_INVALID', reason:'旧凭据失效' }
          : { connection:{ id:'old', robot_name:'Old Robot', platform_name:'Platform' }, recording_selection:{ mode:'local' } } });
        await p.w.platformRecordingSelection();
        assert.match(p.doc.getElementById('platformConnectMessage').textContent, /连接成功/);
        assert.match(p.doc.getElementById('platformConnection').textContent, /Current Robot/);
      } finally { p.dom.window.close(); }
    });
  }
}
