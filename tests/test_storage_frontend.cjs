const { test } = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
let JSDOM = null;
try { ({ JSDOM } = require('jsdom')); } catch (_) {}
if (!JSDOM) {
  test('storage frontend suite skipped when jsdom is not installed', { skip: 'jsdom not installed' }, () => {});
  return;
}

test('universal upload panel: streamlined layout, dynamic categories, smart display name, and embedded web login', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
  const dom = new JSDOM(html, {
    url: 'http://robot.example/',
    runScripts: 'outside-only',
    pretendToBeVisual: true,
  });
  const w = dom.window;
  const doc = w.document;

  // Old HC platform panel removed; single add-target entry lives in storageTargetsPanel (not duplicated in top bar)
  assert.equal(doc.getElementById('platformPanel'), null);
  assert.ok(doc.getElementById('storageSettingsPanel'));
  assert.equal(doc.querySelectorAll('#storageSettingsPanel #storageAddTargetBtn').length, 0);
  assert.equal(doc.querySelectorAll('#storageTargetsPanel #storageAddTargetBtn').length, 1);

  // Secrets must never touch browser localStorage/sessionStorage
  w.Storage.prototype.setItem = () => {
    throw new Error('secrets must not enter browser storage');
  };
  w.HTMLDialogElement.prototype.close = function () {
    this.open = false;
    this.dispatchEvent(new w.Event('close'));
  };
  w.HTMLDialogElement.prototype.showModal = function () { this.open = true; };
  w.confirm = () => true;
  const openedPopups = [];
  w.open = (url, name, features) => {
    const popup = {
      name,
      features,
      closed: false,
      location: { href: url },
      document: { title: '', body: { innerHTML: '' } },
      focus() {},
      close() { this.closed = true; },
    };
    openedPopups.push(popup);
    return popup;
  };
  w.setInterval = () => 1;
  w.clearInterval = () => {};

  const providers = [
    {
      id: 's3',
      name: 'S3 兼容对象存储',
      category: 'object_storage',
      description: 'S3 对象存储',
      auth_mode: 'credentials',
      capabilities: { multipart: true, resumable: true, browse_dirs: true, mkdir: true },
      presets: [
        { id: 'aliyun_oss', name: '阿里云 OSS', values: { endpoint: 'https://oss-cn-hangzhou.aliyuncs.com', region: 'oss-cn-hangzhou' } },
        { id: 'minio', name: 'MinIO / 自建 S3', values: { endpoint: 'http://127.0.0.1:9000', region: 'us-east-1' } },
      ],
      fields: [
        { name: 'endpoint', label: 'Endpoint 地址', type: 'text', required: true },
        { name: 'bucket', label: 'Bucket', type: 'text', required: true },
        { name: 'region', label: 'Region', type: 'text', required: true, default: 'us-east-1' },
        { name: 'access_key_id', label: 'AK', type: 'text', required: true },
        { name: 'secret_access_key', label: 'SK', type: 'password', required: true, secret: true },
        { name: 'base_path', label: '默认目录', type: 'text', default: '/teleop' },
      ],
    },
    {
      id: 'baidu_pan',
      name: '百度网盘',
      category: 'cloud_drive',
      description: '百度网盘',
      auth_mode: 'oauth2',
      capabilities: { browse_dirs: true, mkdir: true, oauth_authorize: true, oauth_qrcode: true, oauth_device_code: true },
      presets: [
        { id: 'baidu_web_cookie', name: '百度网盘 · 网页 Cookie（免 AppKey）', values: { auth_type: 'cookie', base_path: '/teleop_datasets' } },
        { id: 'baidu_openapi', name: '百度网盘 · 官方 OpenAPI（OAuth2）', values: { auth_type: 'openapi', base_path: '/apps/hc_teleop' } },
      ],
      fields: [
        { name: 'auth_type', label: '认证方式', type: 'select', default: 'openapi', options: [{ value: 'cookie', label: 'Cookie' }, { value: 'openapi', label: 'OpenAPI' }], advanced: true },
        { name: 'client_id', label: 'AppKey', type: 'text' },
        { name: 'client_secret', label: 'SecretKey', type: 'password', secret: true },
        { name: 'web_cookie', label: '网页 Cookie / BDUSS', type: 'password', secret: true },
        { name: 'base_path', label: '网盘保存目录', type: 'text', default: '/apps/hc_teleop' },
      ],
    },
    {
      id: 'onedrive',
      name: 'OneDrive',
      category: 'cloud_drive',
      description: 'Microsoft OneDrive',
      auth_mode: 'oauth2',
      capabilities: { browse_dirs: true, mkdir: true, oauth_authorize: true, oauth_device_code: true },
      presets: [
        { id: 'onedrive_personal', name: 'OneDrive 个人版', values: { tenant_id: 'common', base_path: '/robots' } },
        { id: 'onedrive_consumers', name: 'OneDrive 个人账号', values: { tenant_id: 'consumers', base_path: '/robots' } },
      ],
      fields: [
        { name: 'client_id', label: 'Client ID', type: 'text' },
        { name: 'tenant_id', label: 'Tenant ID', type: 'text', default: 'common' },
        { name: 'base_path', label: '默认目录', type: 'text', default: '/robots' },
      ],
    },
    {
      id: 'aliyun_drive',
      name: '阿里云盘',
      category: 'cloud_drive',
      description: '阿里云盘',
      auth_mode: 'oauth2',
      capabilities: { browse_dirs: true, mkdir: true, oauth_authorize: true, oauth_qrcode: true },
      presets: [
        { id: 'aliyun_web_backup', name: '阿里云盘 · 网页扫码（免 AppKey）', values: { auth_type: 'web', drive_type: 'backup', base_path: '/teleop_datasets' } },
        { id: 'aliyun_openapi', name: '阿里云盘 · 官方 OpenAPI（OAuth2）', values: { auth_type: 'openapi', drive_type: 'backup', base_path: '/teleop_datasets' } },
      ],
      fields: [
        { name: 'auth_type', label: '认证方式', type: 'select', default: 'openapi', options: [{ value: 'web', label: 'Web' }, { value: 'openapi', label: 'OpenAPI' }], advanced: true },
        { name: 'client_id', label: 'Client ID', type: 'text' },
        { name: 'client_secret', label: 'Client Secret', type: 'password', secret: true },
        { name: 'drive_type', label: '空间类型', type: 'select', default: 'backup', options: [{ value: 'backup', label: '备份盘' }] },
        { name: 'base_path', label: '默认上传目录', type: 'text', default: '/teleop_datasets' },
      ],
    },
    {
      id: 'huggingface',
      name: 'Hugging Face Hub',
      category: 'dataset_hub',
      description: 'Hugging Face',
      auth_mode: 'token',
      capabilities: { browse_dirs: true },
      presets: [
        { id: 'hf_mirror', name: 'HF-Mirror 国内镜像', values: { endpoint: 'https://hf-mirror.com' } },
      ],
      fields: [
        { name: 'endpoint', label: 'Hub 地址', type: 'text', default: 'https://hf-mirror.com' },
        { name: 'repo_id', label: 'Repo ID', type: 'text', required: true },
        { name: 'token', label: 'Access Token', type: 'password', required: true, secret: true },
      ],
    },
  ];

  const targets = [];
  const jobs = [];
  const settings = { enabled: false, auto_upload: false, default_target_id: null, default_upload_mode: 'preserve_tree', max_concurrency: 2 };
  const calls = [];
  const verifiedSessions = new Set();

  w.fetch = async (url, options = {}) => {
    const body = options.body ? JSON.parse(options.body) : null;
    calls.push({ url, method: options.method || 'GET', body });
    const method = options.method || 'GET';
    if (url === '/api/storage/providers') return { ok: true, json: async () => ({ providers }) };
    if (url === '/api/storage/settings' && method === 'POST') {
      Object.assign(settings, body || {});
      return {
        ok: true,
        json: async () => ({
          settings,
          targets,
          jobs,
          counts: { queued: jobs.filter(j => j.state === 'queued').length, uploading: 0, completed: 0, failed: 0 },
        }),
      };
    }
    if (url === '/api/storage/status') {
      return {
        ok: true,
        json: async () => ({
          settings,
          targets,
          jobs,
          counts: { queued: jobs.filter(j => j.state === 'queued').length, uploading: 0, completed: 0, failed: 0 },
        }),
      };
    }
    if (url === '/api/storage/oauth/web-start' && method === 'POST') {
      if (body.provider === 'aliyun_drive' && body.mode === 'qrcode') {
        return {
          ok: true,
          json: async () => ({
            state: 'ali-qr-1',
            provider: 'aliyun_drive',
            mode: 'qrcode',
            web_qr: true,
            qr_code_url: 'data:image/svg+xml;base64,PHN2Zy8+',
            interval: 2,
          }),
        };
      }
      if (body.provider === 'baidu_pan' && (body.mode === 'cookie' || body.config?.auth_type === 'cookie')) {
        return {
          ok: true,
          json: async () => ({
            state: 'cookie-st-1',
            provider: body.provider,
            mode: 'web_cookie_portal',
            auth_url: 'https://pan.baidu.com/',
          }),
        };
      }
      if (body.provider === 'baidu_pan' && !body.config?.client_id && !body.target_id) {
        return {
          ok: true,
          json: async () => ({
            state: 'setup-st-1',
            provider: body.provider,
            mode: 'setup_required',
            console_url: 'https://pan.baidu.com/union/console/applist',
            redirect_uri: 'http://robot.example/api/storage/oauth/callback',
            needs_client_id: true,
          }),
        };
      }
      if (body.mode === 'device_code') {
        return {
          ok: true,
          json: async () => ({
            state: 'dc-st-1',
            provider: body.provider,
            mode: 'device_code',
            user_code: 'CODE-9999',
            verification_uri: 'https://microsoft.com/devicelogin',
            interval: 5,
          }),
        };
      }
      return {
        ok: true,
        json: async () => ({
          state: 'web-st-1',
          provider: body.provider,
          mode: 'authorize',
          auth_url: 'https://openapi.baidu.com/oauth/2.0/authorize?client_id=app1&state=web-st-1',
          redirect_uri: 'http://robot.example/api/storage/oauth/callback',
        }),
      };
    }
    if (url === '/api/storage/oauth/web-complete' && method === 'POST') {
      const sid = body.state || 'web-st-1';
      verifiedSessions.add(sid);
      const isFirefox = body.source === 'firefox';
      const isCookie = isFirefox || body.config?.auth_type === 'cookie' || String(body.input_value || '').includes('BDUSS=');
      return {
        ok: true,
        json: async () => ({
          ok: true,
          state: sid,
          auth_type: isCookie ? 'cookie' : 'openapi',
          imported_from: isFirefox ? 'Firefox (5hfprbkt.default)' : '',
          has_access_token: true,
          token_preview: isCookie ? 'BDUSS=bd_c•••9999' : 'bd_t•••9999',
          check: { ok: true, account: isCookie ? '一剑飘雪009 (网页 Cookie)' : '测试网盘账号' },
        }),
      };
    }
    if (url === '/api/storage/targets' && method === 'POST') {
      const prov = providers.find(p => p.id === body.provider);
      const oauthConnected = Boolean(body.oauth_session_id && verifiedSessions.has(body.oauth_session_id));
      const created = {
        id: 't-' + (targets.length + 1),
        name: body.name,
        provider: body.provider,
        provider_name: prov.name,
        category: prov.category,
        auth_mode: prov.auth_mode,
        capabilities: prov.capabilities,
        config: { ...body.config, secret_access_key: '' },
        configured_secrets: body.config.secret_access_key ? ['secret_access_key'] : [],
        oauth_connected: oauthConnected,
        is_default: targets.length === 0 || body.set_default === true,
      };
      targets.push(created);
      settings.default_target_id = created.id;
      return { ok: true, json: async () => ({ ok: true, target: created }) };
    }
    if (url === '/api/storage/jobs' && method === 'POST') {
      const created = body.datasets.map((ds, i) => ({
        id: 'job-' + (jobs.length + i + 1),
        dataset_id: ds,
        dataset_name: ds,
        dataset_format: ds.startsWith('lerobot:') ? 'LeRobot' : 'MCAP',
        target_id: body.target_id,
        target_name: targets[0].name,
        remote_path: `${body.remote_dir}/${ds}`,
        upload_mode: body.upload_mode,
        state: 'queued',
        percent: 0,
        total_files: 1,
        completed_files: 0,
        total_bytes: 1024,
        uploaded_bytes: 0,
      }));
      jobs.push(...created);
      return { ok: true, json: async () => ({ ok: true, jobs: created, failed: [] }) };
    }
    return { ok: true, json: async () => ({ ok: true, settings, targets, jobs, counts: {} }) };
  };

  const settle = () => new Promise(r => setTimeout(r, 20));
  w.eval(fs.readFileSync(path.join(root, 'storage_panel.js'), 'utf8'));
  await settle();

  // 1. Empty state: master switch OFF by default, category bar hidden (no empty tabs), default target dropdown hidden, no duplicate preset chips
  assert.equal(doc.getElementById('storageEnabled').checked, false);
  assert.equal(doc.getElementById('storageAutoUpload').disabled, true);
  assert.equal(doc.getElementById('storageFilterRow').hidden, true);
  assert.equal(doc.getElementById('storageCategoryTabs').children.length, 0);
  assert.equal(doc.getElementById('storageDefaultTargetWrap').hidden, true);
  assert.equal(doc.querySelectorAll('.storage-preset-chip').length, 0);
  assert.match(doc.getElementById('storageTargetGrid').textContent, /尚未配置存储目标/);

  // 2. Smart display name behavior inside add modal: auto-switch when untouched, preserve when typed, reset on cancel/close
  doc.getElementById('storageAddTargetBtn').click();
  assert.equal(doc.getElementById('storageTargetDialog').open, true);
  const nameInput = doc.getElementById('storageTargetName');
  assert.equal(nameInput.value, '阿里云 OSS');
  assert.equal(doc.getElementById('storagePresetPicker').hidden, false);
  assert.equal(doc.getElementById('storageWebLoginSection').hidden, true); // S3 does not show web login

  // Switch to Baidu Pan -> defaults to Cookie preset (hides AppKey/SecretKey, shows web_cookie, auto-updates name)
  const findProvBtn = label => [...doc.querySelectorAll('#storageProviderPicker button')].find(b => b.textContent.includes(label));
  findProvBtn('百度网盘').click();
  assert.equal(nameInput.value, '百度网盘 · 网页 Cookie（免 AppKey）');
  assert.equal(doc.getElementById('storagePresetPicker').hidden, false);
  assert.equal(doc.getElementById('storageWebLoginSection').hidden, false);
  assert.equal(doc.querySelector('#storageBasicFields [name="client_id"]').closest('.storage-field').hidden, true);
  assert.equal(doc.querySelector('#storageBasicFields [name="web_cookie"]').closest('.storage-field').hidden, false);

  // Switch to OneDrive -> auto updates to OneDrive default name
  findProvBtn('OneDrive').click();
  assert.equal(nameInput.value, 'OneDrive 个人版');

  // Now type a custom name -> switching provider must preserve custom name
  nameInput.value = '我的自定义训练盘';
  nameInput.oninput();
  findProvBtn('百度网盘').click();
  assert.equal(nameInput.value, '我的自定义训练盘');
  findProvBtn('S3').click();
  assert.equal(nameInput.value, '我的自定义训练盘');

  // Cancel modal -> closing must NOT retain the typed custom name on next open
  doc.getElementById('storageTargetCancel').click();
  assert.equal(doc.getElementById('storageTargetDialog').open, false);
  doc.getElementById('storageAddTargetBtn').click();
  assert.equal(nameInput.value, '阿里云 OSS');

  // 3. Add S3 target -> category tabs show ONLY '对象存储 (1)' (no empty categories or redundant '全部')
  nameInput.value = '实验室 OSS';
  nameInput.oninput();
  doc.querySelector('#storageBasicFields [name="endpoint"]').value = 'https://oss-cn-hangzhou.aliyuncs.com';
  doc.querySelector('#storageBasicFields [name="bucket"]').value = 'robot-bucket';
  doc.querySelector('#storageBasicFields [name="access_key_id"]').value = 'AK123';
  doc.querySelector('#storageBasicFields [name="secret_access_key"]').value = 'SK456';
  await doc.getElementById('storageTargetForm').onsubmit({ preventDefault() {} });
  await settle();
  assert.equal(targets.length, 1);
  assert.equal(doc.getElementById('storageFilterRow').hidden, false);
  assert.equal(doc.getElementById('storageDefaultTargetWrap').hidden, false);
  assert.deepEqual(
    [...doc.querySelectorAll('#storageCategoryTabs button')].map(b => b.textContent),
    ['对象存储 (1)']
  );

  // 4. Add Baidu Pan: Cookie mode opens pan.baidu.com directly (no AppKey needed!), OpenAPI mode guides if AppKey empty
  assert.equal(doc.getElementById('storageWebLoginFrame'), null);
  assert.equal(doc.getElementById('storageOAuthFrame'), null);
  doc.getElementById('storageAddTargetBtn').click();
  findProvBtn('百度网盘').click();
  assert.equal(nameInput.value, '百度网盘 · 网页 Cookie（免 AppKey）');

  // Cookie mode: Firefox auto-import button visible; clicking '打开网盘主页登录' opens https://pan.baidu.com/ directly in centered popup
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, false);
  await doc.getElementById('storageWebLoginOpenBtn').onclick();
  await settle();
  assert.equal(openedPopups.length, 1);
  assert.equal(openedPopups[0].location.href, 'https://pan.baidu.com/');
  assert.match(doc.getElementById('storageWebLoginAltArea').textContent, /pan\.baidu\.com/);

  // Clicking '从本机 Firefox 读取登录态' sends source='firefox' and shows Firefox source confirmation
  await doc.getElementById('storageWebLoginFirefoxBtn').onclick();
  await settle();
  const ffCall = calls.filter(c => c.url === '/api/storage/oauth/web-complete').at(-1);
  assert.equal(ffCall.body.source, 'firefox');
  assert.equal(ffCall.body.input_value, '');
  assert.match(doc.getElementById('storageTargetDialogMsg').textContent, /Firefox \(5hfprbkt\.default\)/);
  assert.match(doc.getElementById('storageWebLoginBadge').textContent, /已保存登录.*一剑飘雪009/);

  // Switch preset to Official OpenAPI -> hides Firefox button, empty AppKey shows setup_required (no extra popup)
  const openApiPresetBtn = [...doc.querySelectorAll('#storagePresetPicker button')].find(b => b.textContent.includes('官方 OpenAPI'));
  openApiPresetBtn.click();
  assert.equal(nameInput.value, '百度网盘 · 官方 OpenAPI（OAuth2）');
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, true);
  assert.equal(doc.querySelector('#storageBasicFields [name="client_id"]').closest('.storage-field').hidden, false);
  assert.equal(doc.querySelector('#storageBasicFields [name="web_cookie"]').closest('.storage-field').hidden, true);

  await doc.getElementById('storageWebLoginOpenBtn').onclick();
  await settle();
  assert.equal(openedPopups.length, 1);
  assert.match(doc.getElementById('storageWebLoginBadge').textContent, /需先填 AppKey/);

  // Switch back to Cookie preset: empty '保存登录' auto-uses Firefox, pasted BDUSS uses manual input without source='firefox'
  const cookiePresetBtn = [...doc.querySelectorAll('#storagePresetPicker button')].find(b => b.textContent.includes('网页 Cookie'));
  cookiePresetBtn.click();
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, false);
  await doc.getElementById('storageWebLoginOpenBtn').onclick();
  await settle();
  assert.equal(openedPopups.length, 2);
  assert.equal(openedPopups[1].location.href, 'https://pan.baidu.com/');

  doc.getElementById('storageWebLoginManualInput').value = '';
  await doc.getElementById('storageWebLoginSaveBtn').onclick();
  await settle();
  const autoSaveCall = calls.filter(c => c.url === '/api/storage/oauth/web-complete').at(-1);
  assert.equal(autoSaveCall.body.source, 'firefox');

  doc.getElementById('storageWebLoginManualInput').value = 'BDUSS=SECRET_BDUSS_VALUE_123456; STOKEN=st1';
  await doc.getElementById('storageWebLoginSaveBtn').onclick();
  await settle();
  const manualSaveCall = calls.filter(c => c.url === '/api/storage/oauth/web-complete').at(-1);
  assert.equal(manualSaveCall.body.source, undefined);
  assert.equal(manualSaveCall.body.input_value, 'BDUSS=SECRET_BDUSS_VALUE_123456; STOKEN=st1');
  assert.equal(doc.getElementById('storageWebLoginWindow').hidden, true);
  assert.match(doc.getElementById('storageWebLoginBadge').textContent, /已保存登录.*一剑飘雪009/);

  // Save target -> sends oauth_session_id -> target is immediately oauth_connected=true (no extra OAuth modal)
  await doc.getElementById('storageTargetForm').onsubmit({ preventDefault() {} });
  await settle();
  assert.equal(targets.length, 2);
  assert.equal(targets[1].oauth_connected, true);
  assert.equal(doc.getElementById('storageOAuthDialog').open, false);

  // Category tabs now show '全部 (2)', '对象存储 (1)', '常见网盘 (1)' — still NO empty categories!
  assert.deepEqual(
    [...doc.querySelectorAll('#storageCategoryTabs button')].map(b => b.textContent),
    ['全部 (2)', '对象存储 (1)', '常见网盘 (1)']
  );

  // 5. Trigger mixed-format upload from datasets page hook (blocked while OFF, works after enabling master switch)
  await w.storageUploadDatasets([
    { id: 'clip1.mcap', name: 'clip1.mcap', format: 'MCAP' },
    { id: 'lerobot:ep1', name: 'ep1', format: 'LeRobot' },
  ]);
  assert.equal(doc.getElementById('storageUploadDialog').open, false);
  doc.getElementById('storageEnabled').checked = true;
  await doc.getElementById('storageEnabled').onchange();
  await settle();
  assert.equal(doc.getElementById('storageAutoUpload').disabled, false);

  await w.storageUploadDatasets([
    { id: 'clip1.mcap', name: 'clip1.mcap', format: 'MCAP' },
    { id: 'lerobot:ep1', name: 'ep1', format: 'LeRobot' },
  ]);
  assert.equal(doc.getElementById('storageUploadDialog').open, true);
  assert.match(doc.getElementById('storageUploadSelectedSummary').textContent, /已选择 2 个数据集/);
  await doc.getElementById('storageUploadForm').onsubmit({ preventDefault() {} });
  await settle();
  assert.equal(jobs.length, 2);
  assert.match(doc.getElementById('storageJobRows').textContent, /clip1\.mcap/);

  // 6. Aliyun Drive Web mode hides Client ID, supports direct QR + Firefox import; Hugging Face supports local token import
  doc.getElementById('storageAddTargetBtn').click();
  findProvBtn('阿里云盘').click();
  assert.equal(doc.querySelector('#storageBasicFields [name="client_id"]').closest('.storage-field').hidden, true);
  assert.equal(doc.getElementById('storageWebLoginQrBtn').hidden, false);
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, false);
  await doc.getElementById('storageWebLoginQrBtn').onclick();
  await settle();
  assert.ok(doc.querySelector('#storageWebLoginAltArea img[src^="data:image/svg+xml"]'));

  findProvBtn('Hugging Face').click();
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, false);
  assert.match(doc.getElementById('storageWebLoginFirefoxBtn').textContent, /本机自动读取/);
  await doc.getElementById('storageWebLoginFirefoxBtn').onclick();
  await settle();
  const hfLocalCall = calls.filter(c => c.url === '/api/storage/oauth/web-complete').at(-1);
  assert.equal(hfLocalCall.body.provider, 'huggingface');
  assert.equal(hfLocalCall.body.source, 'local');
  doc.getElementById('storageTargetCancel').click();

  // 7. Standalone OAuth dialog on OneDrive target supports zero-setup Device Code flow (even with empty client_id!)
  doc.getElementById('storageAddTargetBtn').click();
  findProvBtn('OneDrive').click();
  assert.equal(doc.getElementById('storageWebLoginDeviceBtn').hidden, false);
  assert.equal(doc.getElementById('storageWebLoginFirefoxBtn').hidden, false);
  await doc.getElementById('storageTargetForm').onsubmit({ preventDefault() {} });
  await settle();
  assert.equal(doc.getElementById('storageOAuthDialog').open, true);
  assert.equal(doc.getElementById('storageOAuthFirefoxBtn').hidden, false);
  await doc.getElementById('storageOAuthStartDevice').onclick();
  await settle();
  assert.equal(doc.getElementById('storageOAuthWindow').hidden, false);
  assert.match(doc.getElementById('storageOAuthArea').textContent, /CODE-9999/);

  // Recording start selection shim stays local-safe
  assert.equal((await w.platformRecordingSelection()).mode, 'local');
});

test('storage source modules load independently and the synchronous panel stays in sync', async () => {
  const root = path.resolve(__dirname, '../middleware/core/static');
  const { generateStorageBundle } = await import('../middleware/core/static/modules/build_app_bundle.mjs');
  assert.equal(fs.readFileSync(path.join(root, 'storage_panel.js'), 'utf8'), generateStorageBundle());
  const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
  const panel = html.indexOf('<script src="/static/storage_panel.js');
  assert.ok(panel >= 0 && panel < html.indexOf('<script type="module" src="/static/modules/main.js'));

  const dom = new JSDOM(html, {url: 'http://panel.invalid/'});
  const previous = {window: global.window, document: global.document, fetch: global.fetch};
  const calls = [];
  try {
    global.window = dom.window;
    global.document = dom.window.document;
    global.fetch = async url => {
      calls.push(url);
      const data = url.endsWith('providers') ? {providers: []}
        : {settings: {enabled: true}, targets: [], jobs: [], counts: {}};
      return {ok: true, json: async () => data};
    };
    await import('../middleware/core/static/modules/storage/main.js');
    await new Promise(resolve => setImmediate(resolve));
    assert.deepEqual(calls, ['/api/storage/providers', '/api/storage/status']);
    assert.equal(document.getElementById('storageEnabled').checked, true);
    assert.equal(typeof window.storageUploadDatasets, 'function');
    assert.equal(typeof window.platformUploadBatch, 'function');
    await window.storageRefresh();
    assert.equal(calls.length, 3);
  } finally {
    dom.window.dispatchEvent(new dom.window.Event('pagehide'));
    dom.window.close();
    Object.assign(global, previous);
  }
});
