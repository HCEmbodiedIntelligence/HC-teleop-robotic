// AUTO-GENERATED from middleware/core/static/modules/storage/*.js via build_app_bundle.mjs.
// Edit modules/storage/*.js instead of this file directly, then run build_app_bundle.mjs.
(() => {
  // --- modules/storage/model.js ---
  // Storage status and providers live in memory. Keep credentials on the server.
  const el = id => document.getElementById(id);

  function openStorageDialog(dialog) {
    if (!dialog) return;
    if (typeof window !== 'undefined' && typeof window.hcOpenDialog === 'function') {
      window.hcOpenDialog(dialog);
      return;
    }
    dialog.classList?.add?.('hc-modal-dialog');
    dialog.setAttribute?.('aria-modal', 'true');
    if (typeof dialog.show === 'function') {
      try { if (!dialog.open) dialog.show(); } catch (_) {}
    }
    if (!dialog.open) {
      dialog.setAttribute?.('open', '');
      try { dialog.open = true; } catch (_) {}
    }
  }

  function closeStorageDialog(dialog) {
    if (!dialog) return;
    if (typeof window !== 'undefined' && typeof window.hcCloseDialog === 'function') {
      window.hcCloseDialog(dialog);
      return;
    }
    dialog.classList?.remove?.('hc-modal-dialog');
    try {
      if (typeof dialog.close === 'function') {
        if (dialog.open) dialog.close();
      } else {
        dialog.open = false;
        dialog.removeAttribute?.('open');
      }
    } catch (_) {
      try { dialog.open = false; } catch (_) {}
      try { dialog.removeAttribute?.('open'); } catch (_) {}
    }
  }

  const CATEGORY_LABELS = {
    all: '全部',
    object_storage: '对象存储',
    cloud_drive: '常见网盘',
    protocol: '标准协议 / NAS',
    dataset_hub: '数据集社区',
  };

  let providers = [];
  let state = {
    settings: { enabled: false, auto_upload: false, default_target_id: null, default_upload_mode: 'preserve_tree', max_concurrency: 2 },
    targets: [],
    jobs: [],
    counts: {},
  };

  let selectedProviderId = 's3';

  function formatBytes(bytes) {
    const n = Number(bytes) || 0;
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(2)} MB`;
    return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GB`;
  }

  function formatSpeed(bps) {
    const n = Number(bps) || 0;
    if (n <= 0) return '';
    return `${formatBytes(n)}/s`;
  }

  function notifyToast(text, isError = false) {
    if (typeof window.toast === 'function') window.toast(text, isError);
  }

  function setBanner(text, kind = '') {
    const node = el('storageBanner');
    if (!node) return;
    node.textContent = text || '';
    node.className = 'storage-banner' + (kind ? ' ' + kind : '');
  }

  async function apiCall(path, options = {}) {
    const controller = new AbortController();
    const timer = setTimeout(() => controller.abort(), 30000);
    try {
      const hasBody = options.body !== undefined;
      const resp = await fetch('/api/storage/' + path, {
        cache: 'no-store',
        signal: controller.signal,
        ...options,
        headers: {
          ...(hasBody ? { 'Content-Type': 'application/json' } : {}),
          ...(options.headers || {}),
        },
      });
      const data = await resp.json().catch(() => ({}));
      if (!resp.ok) {
        const msg = data.error || data.reason || `请求失败（HTTP ${resp.status}）`;
        const err = new Error(msg);
        err.code = data.code || '';
        throw err;
      }
      return data;
    } catch (err) {
      if (err.name === 'AbortError') throw new Error('请求超时，请检查网络连接后重试');
      throw err;
    } finally {
      clearTimeout(timer);
    }
  }

  const get = path => apiCall(path);
  const post = (path, body) => apiCall(path, { method: 'POST', body: JSON.stringify(body ?? {}) });
  const put = (path, body) => apiCall(path, { method: 'PUT', body: JSON.stringify(body ?? {}) });
  const del = path => apiCall(path, { method: 'DELETE' });

  function findProvider(id) {
    return providers.find(p => p.id === id) || null;
  }

  function findTarget(id) {
    return (state.targets || []).find(t => t.id === id) || null;
  }

  // Refreshes and settings changes always replace the entire server snapshot.
  let renderStatus;
  function bindStorageView(render) {
    renderStatus = render;
  }

  function selectProvider(id) {
    selectedProviderId = id;
  }

  async function saveSettings(changes) {
    state = await post('settings', changes);
    renderStatus();
  }

  async function loadProviders() {
    try {
      const provRes = await get('providers');
      providers = provRes.providers || [];
    } catch (err) {
      setBanner(`读取存储驱动列表失败：${err.message}`, 'error');
    }
  }

  async function refreshStatus() {
    try {
      state = await get('status');
      renderStatus();
    } catch (err) {
      setBanner(`读取上传状态失败：${err.message}`, 'error');
    }
  }

  // --- modules/storage/login_workspace.js ---
  function openCenteredPopup(url, name) {
    const w = 620;
    const h = 720;
    const screenLeft = typeof window.screenX === 'number' ? window.screenX : (window.screenLeft || 0);
    const screenTop = typeof window.screenY === 'number' ? window.screenY : (window.screenTop || 0);
    const outerW = window.outerWidth || 1280;
    const outerH = window.outerHeight || 800;
    const left = Math.max(0, Math.round(screenLeft + (outerW - w) / 2));
    const top = Math.max(0, Math.round(screenTop + (outerH - h) / 2));
    const features = `popup=yes,width=${w},height=${h},left=${left},top=${top},resizable=yes,scrollbars=yes`;
    const popup = window.open(url || 'about:blank', name, features);
    if (popup && (!url || url === 'about:blank')) {
      try {
        popup.document.title = '正在打开登录窗口…';
        popup.document.body.innerHTML =
          '<div style="font-family:system-ui,sans-serif;display:grid;place-items:center;height:90vh;color:#555;">正在跳转至网盘官方登录页面…</div>';
      } catch (_) {}
    }
    return popup;
  }

  function renderLoginWorkspace(res, targets, popupOpened) {
    const { win, titleEl, urlEl, alt, popoutBtn, copyBtn, setHint } = targets;
    if (win) win.hidden = false;
    const provider = findProvider(res.provider || selectedProviderId);
    const providerName = provider?.name || '网盘';
    if (titleEl) titleEl.textContent = `登录授权 · ${providerName}`;
    if (alt) alt.replaceChildren();

    if (res.mode === 'setup_required') {
      const consoleUrl = res.console_url || '';
      const callbackUrl = res.redirect_uri || `${window.location.origin}/api/storage/oauth/callback`;
      if (urlEl) {
        urlEl.textContent = `回调地址：${callbackUrl}`;
        urlEl.title = callbackUrl;
      }
      if (popoutBtn) popoutBtn.hidden = true;
      if (copyBtn) copyBtn.hidden = false;

      const card = document.createElement('div');
      card.className = 'storage-popup-status-card';
      const h4 = document.createElement('h4');
      h4.textContent = `尚未填写 ${providerName} 应用凭证（AppKey / Client ID）`;
      const p1 = document.createElement('p');
      p1.textContent = res.message
        || '直接登录网盘官网不会产生 OAuth 回调，且浏览器安全策略禁止跨站读取网盘 Cookie。';
      const p2 = document.createElement('p');
      p2.textContent = '步骤：① 点击下方打开开放平台创建应用并复制 AppKey + SecretKey 填到上方 → ② 点击「弹窗内扫码登录」（免配回调地址，推荐）或「弹出登录窗口」自动获取 Access Token。';
      card.append(h4, p1, p2);

      if (consoleUrl) {
        const link = document.createElement('a');
        link.className = 'storage-popup-open-link';
        link.href = consoleUrl;
        link.target = '_blank';
        link.rel = 'noopener noreferrer';
        link.textContent = `前往 ${providerName} 开放平台获取 AppKey / Client ID →`;
        card.append(link);
      }
      if (alt) alt.append(card);
      setHint('若你已通过其他工具获取了 Access Token，也可直接粘贴到下方输入框并点击「保存登录（获取 Access Token）」。');
      return;
    }

    if (res.mode === 'web_cookie_portal' || res.mode === 'web_browser_portal') {
      const url = res.auth_url || 'https://pan.baidu.com/';
      if (urlEl) {
        urlEl.textContent = url;
        urlEl.title = url;
      }
      if (popoutBtn) popoutBtn.hidden = false;
      if (copyBtn) copyBtn.hidden = false;

      let hostLabel = '';
      try { hostLabel = new URL(url).host; } catch (_) {}
      const hostSuffix = hostLabel ? `（${hostLabel}）` : '';
      const card = document.createElement('div');
      card.className = 'storage-popup-status-card';
      const h4 = document.createElement('h4');
      h4.textContent = popupOpened
        ? `已在居中独立窗口打开 ${providerName} 主页${hostSuffix}`
        : `点击下方按钮打开 ${providerName} 主页登录${hostSuffix}`;
      const p1 = document.createElement('p');
      p1.textContent = res.message
        || `步骤：① 在弹出的 ${providerName} 主页扫码或账号登录 → ② 回到此处直接点击「从本机 Firefox 读取登录态」或下方「保存登录」（留空即可自动从本机读取）。`;
      card.append(h4, p1);

      const link = document.createElement('a');
      link.className = 'storage-popup-open-link';
      link.href = url;
      link.target = '_blank';
      link.rel = 'noopener noreferrer';
      link.textContent = popupOpened ? `没看到窗口？点此重新打开 ${providerName} 主页 →` : `打开 ${providerName} 主页 →`;
      card.append(link);
      if (alt) alt.append(card);
      setHint('仅在你点击后从本机 Firefox / 配置读取该网盘登录态并在服务端加密保存，绝不回传明文凭证。');
      return;
    }

    if (res.mode === 'authorize' || res.mode === 'web_portal') {
      const url = res.auth_url || '';
      if (urlEl) {
        urlEl.textContent = url;
        urlEl.title = url;
      }
      if (popoutBtn) popoutBtn.hidden = !url;
      if (copyBtn) copyBtn.hidden = !url;

      const card = document.createElement('div');
      card.className = 'storage-popup-status-card';
      const h4 = document.createElement('h4');
      h4.textContent = popupOpened
        ? `已在居中独立窗口打开 ${providerName} 登录页`
        : `点击下方按钮打开 ${providerName} 独立登录窗口`;
      const p = document.createElement('p');
      p.textContent = res.message
        || '第三方网盘禁止网页内嵌（X-Frame-Options），因此自动以顶层独立小窗打开；登录并同意授权后会自动回调，随后点击下方「保存登录（获取 Access Token）」。';
      card.append(h4, p);

      if (url) {
        const link = document.createElement('a');
        link.className = 'storage-popup-open-link';
        link.href = url;
        link.target = '_blank';
        link.rel = 'noopener noreferrer';
        link.textContent = popupOpened ? '没看到窗口？点此重新打开登录页 →' : '打开独立登录窗口 →';
        card.append(link);
      }
      if (alt) alt.append(card);
      setHint(
        popupOpened
          ? '等待在弹出的独立窗口中完成登录… 完成后将自动回传或可粘贴回调链接/Token 后点击「保存登录」。'
          : '浏览器可能拦截了自动弹窗，请点击上方按钮打开登录窗口，完成后点「保存登录（获取 Access Token）」。'
      );
      return;
    }

    if (res.mode === 'qrcode' || res.mode === 'device_code') {
      const verifyUrl = res.verification_uri || '';
      if (urlEl) {
        urlEl.textContent = verifyUrl || (res.mode === 'qrcode' ? '扫码授权' : '设备码授权');
        urlEl.title = verifyUrl;
      }
      if (popoutBtn) popoutBtn.hidden = !verifyUrl;
      if (copyBtn) copyBtn.hidden = !verifyUrl;

      if (res.qr_code_url) {
        const wrap = document.createElement('div');
        wrap.className = 'storage-qr-wrap';
        const img = document.createElement('img');
        img.src = res.qr_code_url;
        img.alt = `${providerName}扫码登录二维码`;
        img.onerror = () => { wrap.hidden = true; };
        wrap.append(img);
        if (alt) alt.append(wrap);
      }
      if (res.user_code) {
        const codeBox = document.createElement('div');
        codeBox.className = 'storage-device-code';
        codeBox.textContent = res.user_code;
        if (alt) alt.append(codeBox);
      }
      if (verifyUrl && !res.web_qr) {
        const openVerifyBtn = document.createElement('button');
        openVerifyBtn.type = 'button';
        openVerifyBtn.className = 'primary';
        openVerifyBtn.textContent = res.user_code
          ? `复制设备码并打开验证页（${verifyUrl}）`
          : `打开验证页面（${verifyUrl}）`;
        openVerifyBtn.onclick = async () => {
          if (res.user_code) {
            try { await navigator.clipboard?.writeText(res.user_code); } catch (_) {}
            setHint(`已复制设备码 ${res.user_code}，请在弹出的验证页粘贴并确认授权…`, 'ok');
          }
          openCenteredPopup(verifyUrl, 'hc_storage_device_verify');
        };
        if (alt) alt.append(openVerifyBtn);
      }
      const tip = document.createElement('p');
      tip.style.margin = '4px 0 0';
      tip.style.color = 'var(--muted)';
      tip.textContent = res.qr_code_url
        ? `请使用手机 ${providerName} App 扫码（或在验证页输入设备码）确认授权，无需配置回调地址，确认后自动获取 Access Token。`
        : '在验证页输入上方设备码完成登录，完成后自动检测或点击下方「保存登录（获取 Access Token）」。';
      if (alt) alt.append(tip);
      setHint(res.qr_code_url ? '等待手机 App 扫码确认授权…' : '等待在验证页面输入设备码…');
    }
  }

  // --- modules/storage/oauth.js ---
  // Standalone OAuth dialog state
  let oauthTarget = null;
  let oauthSession = null;
  let oauthPollTimer = null;
  let oauthPopup = null;
  let oauthPopupWatch = null;

  // ── Standalone OAuth2 / Embedded Web-Login Dialog (for existing targets) ───

  function stopOAuthPolling() {
    if (oauthPollTimer) {
      clearInterval(oauthPollTimer);
      oauthPollTimer = null;
    }
    if (oauthPopupWatch) {
      clearInterval(oauthPopupWatch);
      oauthPopupWatch = null;
    }
  }

  function setOAuthMsg(text, kind = '') {
    const node = el('storageOAuthMsg');
    if (!node) return;
    node.textContent = text || '';
    node.className = 'storage-banner' + (kind ? ' ' + kind : '');
  }

  function setOAuthHint(text, kind = '') {
    const node = el('storageOAuthHint');
    if (!node) return;
    node.textContent = text || '';
    node.className = 'storage-embedded-hint' + (kind ? ' ' + kind : '');
  }

  function closeOAuthEmbeddedWindow() {
    stopOAuthPolling();
    if (oauthPopup && !oauthPopup.closed) {
      try { oauthPopup.close(); } catch (_) {}
    }
    oauthPopup = null;
    const win = el('storageOAuthWindow');
    if (win) win.hidden = true;
  }

  function openOAuthDialog(target) {
    closeOAuthEmbeddedWindow();
    oauthTarget = target;
    oauthSession = null;
    const provider = findProvider(target.provider);
    const caps = target.capabilities || provider?.capabilities || {};

    el('storageOAuthTitle').textContent = `登录授权：${target.name}（${target.provider_name}）`;
    el('storageOAuthHelp').textContent = provider?.oauth_help || '请选择登录方式完成网盘授权。';
    el('storageOAuthArea').replaceChildren();
    el('storageOAuthManualCode').value = '';
    const isCookieTarget = target.provider === 'baidu_pan' && target.config?.auth_type === 'cookie';
    const isAliyunWebTarget = target.provider === 'aliyun_drive' && target.config?.auth_type !== 'openapi' && !target.config?.client_id;
    const isOneDriveTarget = target.provider === 'onedrive';
    const supportsLocal = isCookieTarget || isAliyunWebTarget || isOneDriveTarget;
    setOAuthMsg(
      target.oauth_connected
        ? '当前已保存授权令牌，可重新登录或退出授权。'
        : isCookieTarget
          ? '请先点「打开网盘主页登录」扫码，再点「从本机 Firefox 读取登录态」自动获取（无需手动 F12）。'
          : isAliyunWebTarget
            ? '可直接点击「手机 App 扫码登录」（免 AppKey），或点「从本机 Firefox 读取登录态」自动获取。'
            : isOneDriveTarget
              ? '可直接点击「设备码登录（免注册应用）」获取 8 位设备码完成授权，无需注册 Azure 应用。'
              : '请选择扫码、设备码或弹出独立窗口完成登录。'
    );
    setOAuthHint('');

    el('storageOAuthStartBrowser').hidden = !isCookieTarget && !isAliyunWebTarget && !caps.oauth_authorize;
    el('storageOAuthStartBrowser').textContent = (isCookieTarget || isAliyunWebTarget) ? '打开网盘主页登录' : '网页登录';
    if (el('storageOAuthFirefoxBtn')) {
      el('storageOAuthFirefoxBtn').hidden = !supportsLocal;
      el('storageOAuthFirefoxBtn').textContent = isOneDriveTarget ? '从本机 Firefox / rclone 读取' : '从本机 Firefox 读取登录态';
    }
    el('storageOAuthStartDevice').hidden = isCookieTarget || !caps.oauth_device_code;
    el('storageOAuthStartDevice').textContent = isOneDriveTarget ? '设备码登录（免注册应用）' : '设备码登录（免回调）';
    el('storageOAuthStartQr').hidden = isCookieTarget || !caps.oauth_qrcode;
    el('storageOAuthDisconnect').hidden = !target.oauth_connected;
    el('storageOAuthManualCode').placeholder = isCookieTarget
      ? '留空直接点右侧自动从本机 Firefox 读取；或手动粘贴 BDUSS / Cookie'
      : isAliyunWebTarget
        ? '扫码后会自动保存；或留空从本机 Firefox 读取 / 粘贴 Refresh Token'
        : '登录完成后直接点右侧保存；如需手动可粘贴回调链接 / 授权码 / Access Token';
    el('storageOAuthExchangeBtn').textContent = (isCookieTarget || isAliyunWebTarget)
      ? '保存登录（自动读取 Firefox / 保存粘贴）'
      : '保存登录（获取 Access Token）';
    openStorageDialog(el('storageOAuthDialog'));
  }

  async function beginOAuthFlow(mode) {
    if (!oauthTarget) return;
    stopOAuthPolling();
    const isCookieTarget = oauthTarget.provider === 'baidu_pan' && oauthTarget.config?.auth_type === 'cookie';
    const isAliyunWebTarget = oauthTarget.provider === 'aliyun_drive' && oauthTarget.config?.auth_type !== 'openapi' && !oauthTarget.config?.client_id;
    const isOneDriveNoApp = oauthTarget.provider === 'onedrive' && !oauthTarget.config?.client_id;
    let effectiveMode = mode;
    if (isCookieTarget && mode === 'authorize') effectiveMode = 'cookie';
    else if ((isAliyunWebTarget || isOneDriveNoApp) && mode === 'authorize') effectiveMode = 'web_portal';
    let popup = null;
    if (effectiveMode === 'authorize' || effectiveMode === 'cookie' || effectiveMode === 'web_portal') {
      popup = openCenteredPopup('about:blank', 'hc_storage_oauth');
      oauthPopup = popup;
    }
    setOAuthMsg('正在发起授权…');
    try {
      const res = await post('oauth/web-start', {
        target_id: oauthTarget.id,
        provider: oauthTarget.provider,
        mode: effectiveMode,
      });
      oauthSession = res;
      let popupOpened = false;
      if ((res.mode === 'authorize' || res.mode === 'web_portal' || res.mode === 'web_cookie_portal' || res.mode === 'web_browser_portal') && res.auth_url) {
        if (popup && !popup.closed) {
          popup.location.href = res.auth_url;
          try { popup.focus(); } catch (_) {}
          popupOpened = true;
        }
      } else if (popup && !popup.closed) {
        try { popup.close(); } catch (_) {}
        oauthPopup = null;
      }

      renderLoginWorkspace(
        res,
        {
          win: el('storageOAuthWindow'),
          titleEl: el('storageOAuthWindowTitle'),
          urlEl: el('storageOAuthUrlDisplay'),
          alt: el('storageOAuthArea'),
          popoutBtn: el('storageOAuthPopoutBtn'),
          copyBtn: el('storageOAuthCopyBtn'),
          setHint: setOAuthHint,
        },
        popupOpened
      );
      setOAuthMsg(
        res.mode === 'qrcode'
          ? '请使用手机网盘 App 扫码确认授权…'
          : res.mode === 'device_code'
            ? '请在验证页输入上方设备码完成授权…'
            : (res.mode === 'web_cookie_portal' || res.mode === 'web_browser_portal')
              ? '请在弹出的网盘主页完成登录，回到此处点击「从本机 Firefox 读取登录态」或「保存登录」。'
              : '请在弹出的独立登录窗口中登录网盘，完成后点击「保存登录（获取 Access Token）」。'
      );
      if (res.mode === 'qrcode' || res.mode === 'device_code') {
        startOAuthPolling((res.interval || 3) * 1000);
      }
    } catch (err) {
      if (popup && !popup.closed) {
        try { popup.close(); } catch (_) {}
      }
      oauthPopup = null;
      setOAuthMsg(err.message, 'error');
    }
  }

  function startOAuthPolling(intervalMs) {
    stopOAuthPolling();
    oauthPollTimer = setInterval(async () => {
      if (!oauthTarget || !oauthSession?.state) return;
      try {
        const res = await post('oauth/web-poll', {
          state: oauthSession.state,
        });
        if (res.status === 'authorized') {
          stopOAuthPolling();
          setOAuthMsg('网盘授权登录成功，已获取 Access Token！', 'ok');
          setOAuthHint('授权成功！', 'ok');
          await refreshStatus();
          setTimeout(() => {
            closeOAuthEmbeddedWindow();
            el('storageOAuthDialog')?.close();
          }, 900);
        } else if (res.status === 'expired') {
          stopOAuthPolling();
          setOAuthMsg(res.message || '授权会话已过期，请重试', 'error');
        } else if (res.message) {
          setOAuthHint(res.message);
        }
      } catch (err) {
        stopOAuthPolling();
        setOAuthMsg(err.message, 'error');
      }
    }, Math.max(2000, intervalMs || 3000));
  }

  function bindOAuthDialog() {
    el('storageOAuthClose').onclick = () => {
      closeOAuthEmbeddedWindow();
      el('storageOAuthDialog').close();
    };
    el('storageOAuthDialog').addEventListener('close', () => {
      closeOAuthEmbeddedWindow();
    });
    el('storageOAuthStartBrowser').onclick = () => void beginOAuthFlow('authorize');
    el('storageOAuthStartDevice').onclick = () => void beginOAuthFlow('device_code');
    el('storageOAuthStartQr').onclick = () => void beginOAuthFlow('qrcode');
    if (el('storageOAuthPopoutBtn')) {
      el('storageOAuthPopoutBtn').onclick = () => {
        const url = oauthSession?.auth_url || oauthSession?.verification_uri || '';
        if (!url) return;
        if (oauthPopup && !oauthPopup.closed) {
          try { oauthPopup.focus(); return; } catch (_) {}
        }
        oauthPopup = openCenteredPopup(url, 'hc_storage_oauth');
      };
    }
    if (el('storageOAuthCopyBtn')) {
      el('storageOAuthCopyBtn').onclick = async () => {
        const url = oauthSession?.auth_url || oauthSession?.verification_uri || '';
        if (!url) return;
        try {
          await navigator.clipboard?.writeText(url);
          setOAuthHint('已复制登录链接到剪贴板', 'ok');
        } catch (_) {
          setOAuthHint(`登录链接：${url}`);
        }
      };
    }
    async function completeOAuthDialogLogin(overrideSource = '') {
      if (!oauthTarget) return;
      const isCookieTarget = oauthTarget.provider === 'baidu_pan' && oauthTarget.config?.auth_type === 'cookie';
      const isAliyunWebTarget = oauthTarget.provider === 'aliyun_drive' && oauthTarget.config?.auth_type !== 'openapi' && !oauthTarget.config?.client_id;
      const manualCode = el('storageOAuthManualCode').value.trim();
      const hasActivePoll = Boolean(oauthSession && (oauthSession.mode === 'qrcode' || oauthSession.mode === 'device_code'));
      const source = overrideSource || ((isCookieTarget || isAliyunWebTarget) && !manualCode && !hasActivePoll ? 'firefox' : '');
      const ffBtn = el('storageOAuthFirefoxBtn');
      const exBtn = el('storageOAuthExchangeBtn');
      if (ffBtn) ffBtn.disabled = true;
      if (exBtn) exBtn.disabled = true;
      setOAuthMsg(
        source === 'firefox'
          ? '正在从本机 Firefox 读取并验证百度网盘登录态…'
          : '正在保存登录并获取 Access Token…'
      );
      try {
        const body = {
          target_id: oauthTarget.id,
          provider: oauthTarget.provider,
          state: oauthSession?.state || '',
          input_value: overrideSource === 'firefox' ? '' : manualCode,
        };
        if (source) body.source = source;
        const res = await post('oauth/web-complete', body);
        const fromLabel = res.imported_from ? `（来自 ${res.imported_from}）` : '';
        const credLabel = res.auth_type === 'cookie' ? 'Cookie / BDUSS' : 'Access Token';
        setOAuthMsg(
          `登录已保存，已验证 ${credLabel}（${res.check?.account || res.token_preview || '已加密'}）${fromLabel}！`,
          'ok'
        );
        await refreshStatus();
        setTimeout(() => {
          closeOAuthEmbeddedWindow();
          el('storageOAuthDialog').close();
        }, 800);
      } catch (err) {
        setOAuthMsg(err.message, 'error');
      } finally {
        if (ffBtn) ffBtn.disabled = false;
        if (exBtn) exBtn.disabled = false;
      }
    }
    if (el('storageOAuthFirefoxBtn')) {
      el('storageOAuthFirefoxBtn').onclick = () => void completeOAuthDialogLogin('firefox');
    }
    el('storageOAuthExchangeBtn').onclick = () => void completeOAuthDialogLogin('');
    el('storageOAuthDisconnect').onclick = async () => {
      if (!oauthTarget) return;
      try {
        await post(`targets/${encodeURIComponent(oauthTarget.id)}/oauth/disconnect`);
        setOAuthMsg('已清除保存的授权令牌', 'ok');
        await refreshStatus();
      } catch (err) {
        setOAuthMsg(err.message, 'error');
      }
    };
  }

  function handleOAuthReply(event) {
    const p = event.data.payload || {};
    stopOAuthPolling();
    if (event.data.ok) {
      setOAuthMsg('网盘授权登录成功！', 'ok');
      setOAuthHint('授权成功！', 'ok');
      void refreshStatus();
      setTimeout(() => {
        closeOAuthEmbeddedWindow();
        el('storageOAuthDialog')?.close();
      }, 900);
    } else {
      setOAuthMsg(p.error || '网盘授权失败', 'error');
    }
  }

  // --- modules/storage/target_editor.js ---
  let editingTargetId = null;
  let selectedPresetId = '';
  let targetNameUserTyped = false;

  // Embedded web-login state inside target modal
  let webLoginSession = null;
  let webLoginConfirmedSessionId = '';
  let webLoginTokenPreview = '';
  let webLoginAccount = '';
  let webLoginPollTimer = null;
  let webLoginPopup = null;
  let webLoginPopupWatch = null;

  // ── Target Add/Edit Modal & Embedded Web Login ─────────────────────────────

  function defaultDisplayName(provider, presetId = '') {
    if (!provider) return '';
    const presets = provider.presets || [];
    if (presets.length > 1) {
      const preset = presets.find(p => p.id === presetId) || presets[0];
      if (preset?.name) return preset.name;
    }
    return provider.name || '';
  }

  function supportsWebLogin(provider) {
    return Boolean(provider && (provider.auth_mode === 'oauth2' || provider.auth_mode === 'token'));
  }

  function stopWebLoginPolling() {
    if (webLoginPollTimer) {
      clearInterval(webLoginPollTimer);
      webLoginPollTimer = null;
    }
    if (webLoginPopupWatch) {
      clearInterval(webLoginPopupWatch);
      webLoginPopupWatch = null;
    }
  }

  function setWebLoginHint(text, kind = '') {
    const node = el('storageWebLoginHint');
    if (!node) return;
    node.textContent = text || '';
    node.className = 'storage-embedded-hint' + (kind ? ' ' + kind : '');
  }

  function closeEmbeddedWebLoginWindow() {
    stopWebLoginPolling();
    if (webLoginPopup && !webLoginPopup.closed) {
      try { webLoginPopup.close(); } catch (_) {}
    }
    webLoginPopup = null;
    const win = el('storageWebLoginWindow');
    const alt = el('storageWebLoginAltArea');
    if (alt) alt.replaceChildren();
    if (win) win.hidden = true;
  }

  function resetWebLoginState() {
    closeEmbeddedWebLoginWindow();
    webLoginSession = null;
    webLoginConfirmedSessionId = '';
    webLoginTokenPreview = '';
    webLoginAccount = '';
    const input = el('storageWebLoginManualInput');
    if (input) input.value = '';
    setWebLoginHint('');
  }

  function resetTargetDialogState() {
    targetNameUserTyped = false;
    editingTargetId = null;
    const nameInput = el('storageTargetName');
    if (nameInput) nameInput.value = '';
    resetWebLoginState();
  }

  function updateWebLoginBadge(existingTarget = null) {
    const badge = el('storageWebLoginBadge');
    if (!badge) return;
    if (webLoginConfirmedSessionId) {
      const detail = webLoginAccount || webLoginTokenPreview || '已获取';
      badge.textContent = `已保存登录 · ${detail}`;
      badge.className = 'storage-badge ok';
      return;
    }
    if (existingTarget && (existingTarget.oauth_connected || (existingTarget.configured_secrets || []).includes('token'))) {
      badge.textContent = '已保存令牌';
      badge.className = 'storage-badge ok';
      return;
    }
    if (webLoginSession) {
      if (webLoginSession.mode === 'setup_required') {
        badge.textContent = '需先填 AppKey 或粘贴 Token';
        badge.className = 'storage-badge warn';
        return;
      }
      badge.textContent = '等待登录保存';
      badge.className = 'storage-badge warn';
      return;
    }
    badge.textContent = '未登录';
    badge.className = 'storage-badge';
  }

  function isBaiduCookieMode(existingTarget = null) {
    if (selectedProviderId !== 'baidu_pan') return false;
    const provider = findProvider('baidu_pan');
    const activePreset = (provider?.presets || []).find(p => p.id === selectedPresetId);
    const presetAuth = activePreset?.values?.auth_type;
    if (presetAuth) return presetAuth === 'cookie';
    const existingAuth = existingTarget?.config?.auth_type;
    if (existingAuth) return existingAuth === 'cookie';
    return selectedPresetId === 'baidu_web_cookie';
  }

  function isAliyunWebMode(existingTarget = null) {
    if (selectedProviderId !== 'aliyun_drive') return false;
    const provider = findProvider('aliyun_drive');
    const activePreset = (provider?.presets || []).find(p => p.id === selectedPresetId);
    const presetAuth = activePreset?.values?.auth_type;
    if (presetAuth) return presetAuth === 'web';
    const existingAuth = existingTarget?.config?.auth_type;
    if (existingAuth) return existingAuth === 'web';
    return selectedPresetId !== 'aliyun_openapi';
  }

  function isLocalImportSupported(providerId, existingTarget = null) {
    if (providerId === 'baidu_pan') return isBaiduCookieMode(existingTarget);
    if (providerId === 'aliyun_drive') return isAliyunWebMode(existingTarget);
    if (providerId === 'onedrive' || providerId === 'huggingface') return true;
    return false;
  }

  function renderWebLoginSection(existingTarget = null) {
    const provider = findProvider(selectedProviderId);
    const section = el('storageWebLoginSection');
    if (!section) return;
    if (!supportsWebLogin(provider)) {
      section.hidden = true;
      closeEmbeddedWebLoginWindow();
      return;
    }
    section.hidden = false;
    const caps = provider.capabilities || {};
    const cookieMode = isBaiduCookieMode(existingTarget);
    const aliyunWeb = isAliyunWebMode(existingTarget);
    const isOneDrive = selectedProviderId === 'onedrive';
    const isHf = selectedProviderId === 'huggingface';
    const openBtn = el('storageWebLoginOpenBtn');
    const firefoxBtn = el('storageWebLoginFirefoxBtn');
    const qrBtn = el('storageWebLoginQrBtn');
    const devBtn = el('storageWebLoginDeviceBtn');
    const saveBtn = el('storageWebLoginSaveBtn');
    const manualInput = el('storageWebLoginManualInput');
    const titleStrong = section.querySelector('.storage-weblogin-meta strong');
    if (titleStrong) {
      if (cookieMode) {
        titleStrong.textContent = '网页登录（免 AppKey · 自动读取本机 Firefox）';
      } else if (aliyunWeb) {
        titleStrong.textContent = '网页扫码登录（免 AppKey · 支持本机 Firefox）';
      } else if (isOneDrive) {
        titleStrong.textContent = '免注册一键登录（内置微软公共客户端 · 自动续期）';
      } else if (isHf) {
        titleStrong.textContent = '令牌登录（支持本机自动读取）';
      } else {
        titleStrong.textContent = '网页登录（获取 Access Token）';
      }
    }
    if (openBtn) {
      if (cookieMode || aliyunWeb) {
        openBtn.textContent = '打开网盘主页登录';
        openBtn.className = cookieMode ? 'primary btn-sm' : 'btn-sm';
        openBtn.hidden = false;
      } else if (isOneDrive) {
        openBtn.textContent = '打开 OneDrive 主页';
        openBtn.className = 'btn-sm';
        openBtn.hidden = false;
      } else if (isHf) {
        openBtn.textContent = '打开令牌页';
        openBtn.className = 'btn-sm';
        openBtn.hidden = false;
      } else {
        openBtn.textContent = '弹出登录窗口';
        openBtn.className = 'primary btn-sm';
        openBtn.hidden = false;
      }
    }
    if (firefoxBtn) {
      firefoxBtn.hidden = !isLocalImportSupported(selectedProviderId, existingTarget);
      if (isHf) {
        firefoxBtn.textContent = '从本机自动读取登录态';
        firefoxBtn.className = 'primary btn-sm';
      } else if (isOneDrive) {
        firefoxBtn.textContent = '从本机 Firefox / rclone 读取';
        firefoxBtn.className = 'btn-sm';
      } else {
        firefoxBtn.textContent = '从本机 Firefox 读取登录态';
        firefoxBtn.className = 'btn-sm';
      }
    }
    if (qrBtn) {
      qrBtn.hidden = cookieMode || !caps.oauth_qrcode;
      qrBtn.textContent = aliyunWeb ? '弹窗内扫码登录（免 AppKey）' : '弹窗内扫码登录';
      qrBtn.className = aliyunWeb ? 'primary btn-sm' : 'btn-sm';
    }
    if (devBtn) {
      devBtn.hidden = cookieMode || !caps.oauth_device_code;
      devBtn.textContent = isOneDrive ? '设备码登录（免注册应用）' : '设备码登录';
      devBtn.className = isOneDrive ? 'primary btn-sm' : 'btn-sm';
    }
    if (saveBtn) {
      if (cookieMode) {
        saveBtn.textContent = '保存登录（自动读取 Firefox / 保存粘贴）';
      } else if (aliyunWeb) {
        saveBtn.textContent = '保存登录（自动读取 Firefox / 保存 Token）';
      } else if (isHf) {
        saveBtn.textContent = '保存登录（自动读取本机 / 保存粘贴）';
      } else {
        saveBtn.textContent = '保存登录（获取 Access Token）';
      }
    }
    if (manualInput) {
      if (cookieMode) {
        manualInput.placeholder = '留空直接点右侧自动从本机 Firefox 读取；或手动粘贴 BDUSS / Cookie';
      } else if (aliyunWeb) {
        manualInput.placeholder = '扫码成功后会自动保存；留空点右侧可读取本机 Firefox，或粘贴 Refresh Token';
      } else if (isOneDrive) {
        manualInput.placeholder = '设备码授权后会自动保存；如需手动可粘贴回调链接 / 授权码 / Access Token';
      } else if (isHf) {
        manualInput.placeholder = '留空直接点右侧从本机自动读取；或粘贴 hf_... Access Token';
      } else {
        manualInput.placeholder = '登录完成后直接点右侧保存；如需手动可粘贴回调链接 / 授权码 / Access Token';
      }
    }
    updateWebLoginBadge(existingTarget);
  }

  function applyConfirmedWebLogin(res) {
    stopWebLoginPolling();
    webLoginConfirmedSessionId = res.state || webLoginSession?.state || '';
    webLoginTokenPreview = res.token_preview || '';
    webLoginAccount = res.check?.account || '';
    updateWebLoginBadge(editingTargetId ? findTarget(editingTargetId) : null);

    // If Hugging Face / token / Baidu Cookie got credential via web login, update field placeholder
    const form = el('storageTargetForm');
    const tokInput = form?.querySelector('[name="token"]');
    if (tokInput && webLoginConfirmedSessionId) {
      tokInput.required = false;
      tokInput.placeholder = `已通过网页登录获取 Access Token（${webLoginTokenPreview || '已加密'}），可直接保存目标`;
    }
    const cookieInput = form?.querySelector('[name="web_cookie"]');
    if (cookieInput && webLoginConfirmedSessionId && res.auth_type === 'cookie') {
      cookieInput.placeholder = `已验证并加密暂存（${webLoginTokenPreview || 'BDUSS'}），可直接保存目标`;
    }

    const credLabel = res.auth_type === 'cookie' ? 'Cookie / BDUSS' : 'Access Token';
    const fromLabel = res.imported_from ? `（来自 ${res.imported_from}）` : '';
    const summary = webLoginAccount
      ? `已保存登录并验证 ${credLabel}（${webLoginAccount}）${fromLabel}`
      : `已保存登录并获取 ${credLabel}（${webLoginTokenPreview || '已加密暂存'}）${fromLabel}`;
    const msg = el('storageTargetDialogMsg');
    if (msg) {
      msg.textContent = editingTargetId ? `${summary}，已更新到目标。` : `${summary}，请点击「保存目标」完成添加。`;
      msg.className = 'storage-banner ok';
    }
    setWebLoginHint(summary, 'ok');
    closeEmbeddedWebLoginWindow();
  }

  function startEmbeddedWebLoginPolling(intervalMs) {
    if (webLoginPollTimer) {
      clearInterval(webLoginPollTimer);
      webLoginPollTimer = null;
    }
    webLoginPollTimer = setInterval(async () => {
      if (!webLoginSession?.state) return;
      try {
        const res = await post('oauth/web-poll', { state: webLoginSession.state });
        if (res.status === 'authorized') {
          applyConfirmedWebLogin(res);
          if (editingTargetId) await refreshStatus();
        } else if (res.status === 'expired') {
          stopWebLoginPolling();
          setWebLoginHint(res.message || '登录会话已过期，请重新打开网页登录', 'error');
        } else if (res.message) {
          setWebLoginHint(res.message);
        }
      } catch (err) {
        stopWebLoginPolling();
        setWebLoginHint(err.message, 'error');
      }
    }, Math.max(2000, intervalMs || 3000));
  }

  async function startEmbeddedWebLogin(mode = 'authorize') {
    stopWebLoginPolling();
    const provider = findProvider(selectedProviderId);
    const payload = collectTargetForm();
    const existingTarget = editingTargetId ? findTarget(editingTargetId) : null;
    const cookieMode = isBaiduCookieMode(existingTarget);
    const aliyunWeb = isAliyunWebMode(existingTarget);
    const isOneDrive = selectedProviderId === 'onedrive';
    let effectiveMode = mode;
    if (cookieMode && mode === 'authorize') {
      effectiveMode = 'cookie';
    } else if ((aliyunWeb || isOneDrive) && mode === 'authorize') {
      // When user clicks '打开网盘主页登录' / '打开 OneDrive 主页', open the cloud drive web portal directly
      effectiveMode = 'web_portal';
    }
    const wantsPopup = (
      effectiveMode === 'cookie'
      || effectiveMode === 'web_portal'
      || (effectiveMode === 'authorize' && Boolean(payload.config?.client_id || provider?.has_server_oauth_app || provider?.auth_mode === 'token'))
    );
    // Open centered top-level popup synchronously inside click handler only when we actually have a login URL to navigate to
    let popup = null;
    if (wantsPopup) {
      popup = openCenteredPopup('about:blank', 'hc_storage_weblogin');
      webLoginPopup = popup;
    }
    const win = el('storageWebLoginWindow');
    if (win) win.hidden = false;
    setWebLoginHint('正在初始化登录会话…');
    try {
      const res = await post('oauth/web-start', {
        provider: selectedProviderId,
        target_id: editingTargetId || undefined,
        config: payload.config,
        mode: effectiveMode,
      });
      webLoginSession = res;
      let popupOpened = false;
      if ((res.mode === 'authorize' || res.mode === 'web_portal' || res.mode === 'web_cookie_portal' || res.mode === 'web_browser_portal') && res.auth_url) {
        if (popup && !popup.closed) {
          popup.location.href = res.auth_url;
          try { popup.focus(); } catch (_) {}
          popupOpened = true;
        }
      } else if (popup && !popup.closed) {
        try { popup.close(); } catch (_) {}
        webLoginPopup = null;
      }

      updateWebLoginBadge(existingTarget);
      renderLoginWorkspace(
        res,
        {
          win: el('storageWebLoginWindow'),
          titleEl: el('storageWebLoginWindowTitle'),
          urlEl: el('storageWebLoginUrlDisplay'),
          alt: el('storageWebLoginAltArea'),
          popoutBtn: el('storageWebLoginPopoutBtn'),
          copyBtn: el('storageWebLoginCopyBtn'),
          setHint: setWebLoginHint,
        },
        popupOpened
      );
      if (popupOpened && popup) {
        webLoginPopupWatch = setInterval(() => {
          if (popup.closed) {
            clearInterval(webLoginPopupWatch);
            webLoginPopupWatch = null;
            if (!webLoginConfirmedSessionId) {
              setWebLoginHint(
                (res.mode === 'web_cookie_portal' || res.mode === 'web_browser_portal')
                  ? '登录窗口已关闭。请点击「从本机 Firefox 读取登录态」或下方「保存登录」自动获取。'
                  : '登录窗口已关闭。如已完成登录，请点击下方「保存登录（获取 Access Token）」。'
              );
            }
          }
        }, 800);
      }
      if (res.mode === 'qrcode' || res.mode === 'device_code') {
        startEmbeddedWebLoginPolling((res.interval || 3) * 1000);
      }
    } catch (err) {
      if (popup && !popup.closed) {
        try { popup.close(); } catch (_) {}
      }
      webLoginPopup = null;
      setWebLoginHint(err.message, 'error');
    }
  }

  async function saveEmbeddedWebLogin(overrideSource = '') {
    const btn = el('storageWebLoginSaveBtn');
    const firefoxBtn = el('storageWebLoginFirefoxBtn');
    const manualInput = el('storageWebLoginManualInput');
    const win = el('storageWebLoginWindow');
    const dialogMsg = el('storageTargetDialogMsg');
    const manualVal = manualInput ? manualInput.value.trim() : '';
    const existingTarget = editingTargetId ? findTarget(editingTargetId) : null;
    const cookieMode = isBaiduCookieMode(existingTarget);
    const aliyunWeb = isAliyunWebMode(existingTarget);
    const isOneDriveWeb = selectedProviderId === 'onedrive' && webLoginSession?.mode === 'web_browser_portal';
    const isHf = selectedProviderId === 'huggingface';
    const hasActivePollSession = Boolean(webLoginSession && (webLoginSession.mode === 'qrcode' || webLoginSession.mode === 'device_code'));
    const autoLocalSource = (!manualVal && !hasActivePollSession && (cookieMode || aliyunWeb || isOneDriveWeb || isHf))
      ? (isHf ? 'local' : 'firefox')
      : '';
    const source = overrideSource || autoLocalSource;

    if (btn) btn.disabled = true;
    if (firefoxBtn) firefoxBtn.disabled = true;
    const progressMsg = source
      ? (isHf ? '正在从本机读取并验证 Hugging Face 令牌…' : '正在从本机 Firefox / 配置读取并验证网盘登录态…')
      : cookieMode
        ? '正在验证并加密保存 Cookie / BDUSS…'
        : '正在保存登录并获取 Access Token…';
    setWebLoginHint(progressMsg);
    if (dialogMsg && (!win || win.hidden)) {
      dialogMsg.textContent = progressMsg;
      dialogMsg.className = 'storage-banner';
    }
    try {
      const payload = collectTargetForm();
      const body = {
        state: webLoginSession?.state || webLoginConfirmedSessionId || '',
        target_id: editingTargetId || undefined,
        provider: selectedProviderId,
        config: payload.config,
        input_value: overrideSource ? '' : manualVal,
      };
      if (source) body.source = source;
      const res = await post('oauth/web-complete', body);
      if (manualInput) manualInput.value = '';
      applyConfirmedWebLogin(res);
      if (editingTargetId) await refreshStatus();
    } catch (err) {
      setWebLoginHint(err.message, 'error');
      if (dialogMsg && (!win || win.hidden)) {
        dialogMsg.textContent = err.message;
        dialogMsg.className = 'storage-banner error';
      }
    } finally {
      if (btn) btn.disabled = false;
      if (firefoxBtn) firefoxBtn.disabled = false;
    }
  }

  function renderProviderPicker() {
    const picker = el('storageProviderPicker');
    if (!picker) return;
    picker.replaceChildren();
    for (const p of providers) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'storage-provider-btn' + (selectedProviderId === p.id ? ' selected' : '');
      btn.disabled = Boolean(editingTargetId);
      const strong = document.createElement('strong');
      strong.textContent = p.name;
      const small = document.createElement('small');
      small.textContent = CATEGORY_LABELS[p.category] || p.category;
      btn.append(strong, small);
      btn.onclick = () => {
        if (selectedProviderId === p.id) return;
        selectProvider(p.id);
        selectedPresetId = p.presets?.[0]?.id || '';
        resetWebLoginState();
        const nameInput = el('storageTargetName');
        if (nameInput && !editingTargetId && !targetNameUserTyped) {
          nameInput.value = defaultDisplayName(p, selectedPresetId);
        }
        el('storageTargetDialogMsg').textContent = '';
        el('storageTargetDialogMsg').className = 'storage-banner';
        renderProviderPicker();
        renderPresetsAndFields(null);
      };
      picker.append(btn);
    }
  }

  function renderPresetsAndFields(existingTarget, overridePresetValues = null) {
    const provider = findProvider(selectedProviderId);
    const descEl = el('storageProviderDesc');
    const presetsWrap = el('storagePresetPicker');
    const basicGrid = el('storageBasicFields');
    const advWrap = el('storageAdvancedWrap');
    const advGrid = el('storageAdvancedFields');
    if (!provider || !basicGrid) return;

    if (descEl) descEl.textContent = provider.description + (provider.oauth_help ? ' ' + provider.oauth_help : '');

    const presets = provider.presets || [];
    if (presetsWrap) {
      presetsWrap.replaceChildren();
      presetsWrap.hidden = presets.length <= 1;
      if (presets.length > 1) {
        for (const preset of presets) {
          const btn = document.createElement('button');
          btn.type = 'button';
          btn.className = selectedPresetId === preset.id ? 'selected' : '';
          btn.textContent = preset.name;
          btn.title = preset.description || '';
          btn.onclick = () => {
            selectedPresetId = preset.id;
            resetWebLoginState();
            const nameInput = el('storageTargetName');
            if (nameInput && !editingTargetId && !targetNameUserTyped) {
              nameInput.value = defaultDisplayName(provider, selectedPresetId);
            }
            renderPresetsAndFields(existingTarget, preset.values || {});
          };
          presetsWrap.append(btn);
        }
      }
    }

    const activePreset = presets.find(p => p.id === selectedPresetId);
    const baseValues = existingTarget
      ? { ...(existingTarget.config || {}), ...(overridePresetValues || {}) }
      : { ...(activePreset?.values || {}), ...(overridePresetValues || {}) };
    const configuredSecrets = new Set(existingTarget?.configured_secrets || []);
    const secretHints = existingTarget?.secret_hints || {};

    basicGrid.replaceChildren();
    advGrid.replaceChildren();
    let hasAdvanced = false;
    const baiduCookieMode = isBaiduCookieMode(existingTarget);
    const aliyunWebMode = isAliyunWebMode(existingTarget);

    for (const field of provider.fields || []) {
      const hiddenForBaiduMode = selectedProviderId === 'baidu_pan' && (
        (baiduCookieMode && ['client_id', 'client_secret', 'redirect_uri_override', 'manual_access_token', 'manual_refresh_token'].includes(field.name))
        || (!baiduCookieMode && field.name === 'web_cookie')
      );
      const hiddenForAliyunMode = selectedProviderId === 'aliyun_drive'
        && aliyunWebMode
        && ['client_id', 'client_secret', 'redirect_uri_override'].includes(field.name);
      const hiddenForMode = hiddenForBaiduMode || hiddenForAliyunMode;
      const container = document.createElement('div');
      container.className = 'storage-field' + (field.type === 'textarea' ? ' full' : '');
      if (hiddenForMode) container.hidden = true;
      const val = baseValues[field.name] !== undefined && baseValues[field.name] !== ''
        ? baseValues[field.name]
        : field.default;

      if (field.type === 'boolean') {
        container.classList.add('storage-field-check');
        const input = document.createElement('input');
        input.type = 'checkbox';
        input.name = field.name;
        input.checked = Boolean(val);
        const label = document.createElement('label');
        label.textContent = field.label;
        label.prepend(input);
        container.append(label);
      } else {
        const hasSessionToken = field.name === 'token' && Boolean(webLoginConfirmedSessionId);
        const isSecretSatisfied = configuredSecrets.has(field.name) || hasSessionToken;
        const label = document.createElement('label');
        label.textContent = field.label + (field.required && !isSecretSatisfied ? ' *' : '');
        let input;
        if (field.type === 'select') {
          input = document.createElement('select');
          for (const opt of field.options || []) {
            input.append(new Option(opt.label, opt.value));
          }
          input.value = val !== undefined ? String(val) : '';
        } else if (field.type === 'textarea') {
          input = document.createElement('textarea');
          input.value = field.secret ? '' : String(val ?? '');
        } else {
          input = document.createElement('input');
          input.type = field.type === 'password' ? 'password' : field.type === 'number' ? 'number' : 'text';
          input.autocomplete = 'off';
          input.value = field.secret ? '' : String(val ?? '');
        }
        input.name = field.name;
        if (field.required && !isSecretSatisfied) input.required = true;
        if (hasSessionToken) {
          input.placeholder = `已通过网页登录获取 Access Token（${webLoginTokenPreview || '已加密'}），可直接保存目标`;
        } else if (field.secret && configuredSecrets.has(field.name)) {
          input.placeholder = `已加密保存（${secretHints[field.name] || '••••'}），留空保持不变`;
        } else if (field.placeholder) {
          input.placeholder = field.placeholder;
        }
        container.append(label, input);
      }

      if (field.help) {
        const help = document.createElement('span');
        help.className = 'field-help';
        help.textContent = field.help;
        container.append(help);
      }

      if (field.advanced) {
        if (!hiddenForMode) hasAdvanced = true;
        advGrid.append(container);
      } else {
        basicGrid.append(container);
      }
    }
    if (advWrap) advWrap.hidden = !hasAdvanced;
    renderWebLoginSection(existingTarget);
  }

  function collectTargetForm() {
    const provider = findProvider(selectedProviderId);
    const form = el('storageTargetForm');
    const config = {};
    for (const field of provider?.fields || []) {
      const input = form.querySelector(`[name="${field.name}"]`);
      if (!input) continue;
      if (field.type === 'boolean') config[field.name] = input.checked;
      else if (field.type === 'number') config[field.name] = input.value === '' ? field.default : Number(input.value);
      else config[field.name] = input.value.trim();
    }
    return {
      name: el('storageTargetName').value.trim(),
      provider: selectedProviderId,
      preset: selectedPresetId,
      config,
      set_default: el('storageTargetDefault')?.checked === true,
      oauth_session_id: webLoginConfirmedSessionId || undefined,
    };
  }

  function openTargetDialog(target = null, presetProviderId = null, presetId = null) {
    resetWebLoginState();
    editingTargetId = target ? target.id : null;
    selectProvider(target ? target.provider : (presetProviderId || providers[0]?.id || 's3'));
    const provider = findProvider(selectedProviderId);
    selectedPresetId = target ? (target.preset || '') : (presetId || provider?.presets?.[0]?.id || '');

    el('storageTargetDialogTitle').textContent = target ? `编辑存储目标：${target.name}` : '添加存储目标 / 网盘';
    const nameInput = el('storageTargetName');
    targetNameUserTyped = Boolean(target);
    nameInput.value = target ? target.name : defaultDisplayName(provider, selectedPresetId);
    if (el('storageTargetDefault')) {
      el('storageTargetDefault').checked = target ? target.is_default : !(state.targets || []).length;
    }
    el('storageTargetDialogMsg').textContent = '';
    el('storageTargetDialogMsg').className = 'storage-banner';

    renderProviderPicker();
    renderPresetsAndFields(target);
    openStorageDialog(el('storageTargetDialog'));
  }

  function bindTargetEditor() {
    // Target dialog events
    el('storageTargetName').oninput = () => {
      targetNameUserTyped = el('storageTargetName').value.trim().length > 0;
    };
    const closeTargetDialog = () => {
      resetTargetDialogState();
      closeStorageDialog(el('storageTargetDialog'));
    };
    el('storageTargetCancel').onclick = closeTargetDialog;
    if (el('storageTargetCloseX')) el('storageTargetCloseX').onclick = closeTargetDialog;
    el('storageTargetDialog').addEventListener('close', () => {
      resetTargetDialogState();
    });

    // Embedded web-login events inside target dialog
    if (el('storageWebLoginOpenBtn')) el('storageWebLoginOpenBtn').onclick = () => void startEmbeddedWebLogin('authorize');
    if (el('storageWebLoginFirefoxBtn')) {
      el('storageWebLoginFirefoxBtn').onclick = () => void saveEmbeddedWebLogin(selectedProviderId === 'huggingface' ? 'local' : 'firefox');
    }
    if (el('storageWebLoginQrBtn')) el('storageWebLoginQrBtn').onclick = () => void startEmbeddedWebLogin('qrcode');
    if (el('storageWebLoginDeviceBtn')) el('storageWebLoginDeviceBtn').onclick = () => void startEmbeddedWebLogin('device_code');
    if (el('storageWebLoginCloseBtn')) el('storageWebLoginCloseBtn').onclick = closeEmbeddedWebLoginWindow;
    if (el('storageWebLoginPopoutBtn')) {
      el('storageWebLoginPopoutBtn').onclick = () => {
        const url = webLoginSession?.auth_url || webLoginSession?.verification_uri || '';
        if (!url) return;
        if (webLoginPopup && !webLoginPopup.closed) {
          try { webLoginPopup.focus(); return; } catch (_) {}
        }
        webLoginPopup = openCenteredPopup(url, 'hc_storage_weblogin');
      };
    }
    if (el('storageWebLoginCopyBtn')) {
      el('storageWebLoginCopyBtn').onclick = async () => {
        const url = webLoginSession?.mode === 'setup_required'
          ? (webLoginSession?.redirect_uri || `${window.location.origin}/api/storage/oauth/callback`)
          : (webLoginSession?.auth_url || webLoginSession?.verification_uri || '');
        if (!url) return;
        try {
          await navigator.clipboard?.writeText(url);
          setWebLoginHint(
            webLoginSession?.mode === 'setup_required' ? '已复制回调地址到剪贴板' : '已复制登录链接到剪贴板',
            'ok'
          );
        } catch (_) {
          setWebLoginHint(`链接：${url}`);
        }
      };
    }
    if (el('storageWebLoginSaveBtn')) el('storageWebLoginSaveBtn').onclick = () => void saveEmbeddedWebLogin();

    el('storageTargetTestBtn').onclick = async () => {
      const msg = el('storageTargetDialogMsg');
      msg.textContent = '正在测试连接…';
      msg.className = 'storage-banner';
      try {
        const payload = collectTargetForm();
        const res = await post('targets/test', { ...payload, target_id: editingTargetId });
        msg.textContent = res.message || '连接测试成功';
        msg.className = 'storage-banner ok';
      } catch (err) {
        msg.textContent = `测试失败：${err.message}`;
        msg.className = 'storage-banner error';
      }
    };
    el('storageTargetForm').onsubmit = async event => {
      event.preventDefault();
      const msg = el('storageTargetDialogMsg');
      msg.textContent = '正在保存…';
      msg.className = 'storage-banner';
      try {
        const payload = collectTargetForm();
        const res = editingTargetId
          ? await put(`targets/${encodeURIComponent(editingTargetId)}`, payload)
          : await post('targets', payload);
        resetTargetDialogState();
        el('storageTargetDialog').close();
        await refreshStatus();
        const saved = res.target;
        setBanner(`存储目标「${saved.name}」已保存`, 'ok');
        if (saved.auth_mode === 'oauth2' && !saved.oauth_connected) {
          openOAuthDialog(saved);
        }
      } catch (err) {
        msg.textContent = err.message;
        msg.className = 'storage-banner error';
      }
    };
  }

  function handleTargetLoginReply(event) {
    if (!el('storageTargetDialog')?.open || !webLoginSession) return false;
    const p = event.data.payload || {};
    if (event.data.ok) {
      webLoginConfirmedSessionId = p.state || webLoginSession.state;
      webLoginTokenPreview = p.token_preview || webLoginTokenPreview;
      webLoginAccount = p.check?.account || webLoginAccount;
      updateWebLoginBadge(editingTargetId ? findTarget(editingTargetId) : null);
      setWebLoginHint(
        '已检测到网盘登录成功！请点击下方「保存登录（获取 Access Token）」确认保存。',
        'ok'
      );
    } else {
      setWebLoginHint(p.error || '网盘授权失败', 'error');
    }
    return true;
  }

  // --- modules/storage/uploads.js ---
  // Remote browser state
  let browseTargetId = null;
  let browsePath = '/';
  let browseOnPick = null;

  // Upload dialog state
  let uploadPreselected = []; // [{ id, name, format }]

  // ── Remote Directory Browser Dialog ────────────────────────────────────────

  async function loadBrowseDir(path) {
    browsePath = path || '/';
    const crumbs = el('storageBrowseCrumbs');
    const listEl = el('storageBrowseList');
    const msgEl = el('storageBrowseMsg');
    if (msgEl) msgEl.textContent = '正在加载远端目录…';
    if (crumbs) {
      crumbs.replaceChildren();
      const rootBtn = document.createElement('button');
      rootBtn.type = 'button';
      rootBtn.textContent = '/';
      rootBtn.onclick = () => void loadBrowseDir('/');
      crumbs.append(rootBtn);
      const segs = browsePath.split('/').filter(Boolean);
      let acc = '';
      for (const seg of segs) {
        acc += '/' + seg;
        const sep = document.createElement('span');
        sep.textContent = '›';
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.textContent = seg;
        const targetAcc = acc;
        btn.onclick = () => void loadBrowseDir(targetAcc);
        crumbs.append(sep, btn);
      }
    }
    try {
      const res = await get(
        `targets/${encodeURIComponent(browseTargetId)}/browse?path=${encodeURIComponent(browsePath)}`
      );
      browsePath = res.path || browsePath;
      listEl.replaceChildren();
      const entries = res.entries || [];
      if (!entries.length) {
        const empty = document.createElement('div');
        empty.className = 'storage-dir-row';
        empty.style.color = 'var(--muted)';
        empty.textContent = '当前目录为空';
        listEl.append(empty);
      } else {
        for (const entry of entries) {
          const row = document.createElement('div');
          row.className = 'storage-dir-row' + (entry.is_dir ? ' is-dir' : '');
          const left = document.createElement('span');
          left.textContent = (entry.is_dir ? '📁 ' : '📄 ') + entry.name;
          const right = document.createElement('span');
          right.style.fontSize = '12px';
          right.style.color = 'var(--muted)';
          right.textContent = entry.is_dir ? '进入' : formatBytes(entry.size);
          row.append(left, right);
          if (entry.is_dir) {
            row.onclick = () => void loadBrowseDir(entry.path);
          }
          listEl.append(row);
        }
      }
      if (msgEl) msgEl.textContent = `当前路径：${browsePath}`;
    } catch (err) {
      if (msgEl) msgEl.textContent = `加载目录失败：${err.message}`;
    }
  }

  function openBrowseDialog(targetId, initialPath, onPick) {
    browseTargetId = targetId;
    browseOnPick = onPick;
    el('storageBrowseNewFolder').value = '';
    openStorageDialog(el('storageBrowseDialog'));
    void loadBrowseDir(initialPath || '/');
  }

  // ── Upload Datasets Dialog (shared by #uploads & #datasets) ────────────────

  async function openUploadDialog(preselected = []) {
    if (state.settings?.enabled !== true) {
      setBanner('上传总开关已关闭，请先开启上传功能', 'error');
      notifyToast('上传总开关已关闭，请先在「上传管理」页开启上传功能', true);
      return;
    }
    if (!(state.targets || []).length) {
      notifyToast('请先在「上传管理」页添加一个网盘或对象存储目标', true);
      openTargetDialog();
      return;
    }
    uploadPreselected = preselected || [];
    const targetSel = el('storageUploadTarget');
    targetSel.replaceChildren(
      ...(state.targets || []).map(t => new Option(`${t.name}（${t.provider_name}）`, t.id))
    );
    targetSel.value = state.settings?.default_target_id || state.targets[0].id;
    const chosenTarget = findTarget(targetSel.value);
    el('storageUploadRemoteDir').value = chosenTarget?.config?.base_path || '/';
    el('storageUploadModeSelect').value = state.settings?.default_upload_mode || 'preserve_tree';
    el('storageUploadError').textContent = '';

    const summary = el('storageUploadSelectedSummary');
    const pickerWrap = el('storageUploadDatasetPickerWrap');
    const picker = el('storageUploadDatasetPicker');
    if (uploadPreselected.length > 0) {
      summary.hidden = false;
      pickerWrap.hidden = true;
      summary.textContent = uploadPreselected.length === 1
        ? `待上传数据集：${uploadPreselected[0].name}（${uploadPreselected[0].format || 'MCAP'}）`
        : `已选择 ${uploadPreselected.length} 个数据集：${uploadPreselected.map(i => i.name).join('、')}`;
    } else {
      summary.hidden = true;
      pickerWrap.hidden = false;
      picker.textContent = '正在读取本地数据集列表…';
      try {
        const resp = await fetch('/api/recordings?format=all&compact=1', { cache: 'no-store' });
        const data = await resp.json();
        const files = (data.files || []).filter(f => !f.is_current && f.export_state !== 'exporting' && f.export_state !== 'error');
        picker.replaceChildren();
        if (!files.length) {
          picker.textContent = '暂无可上传的本地数据集。';
        } else {
          for (const f of files) {
            const label = document.createElement('label');
            label.className = 'storage-dataset-option';
            const cb = document.createElement('input');
            cb.type = 'checkbox';
            cb.value = f.id || f.filename;
            const text = document.createElement('span');
            text.textContent = `${f.filename} (${f.format || 'MCAP'}, ${f.size_human || formatBytes(f.size_bytes)})`;
            label.append(cb, text);
            picker.append(label);
          }
        }
      } catch (err) {
        picker.textContent = `加载本地数据集失败：${err.message}`;
      }
    }
    openStorageDialog(el('storageUploadDialog'));
  }

  function bindUploadDialogs() {
    // Browse dialog events
    el('storageBrowseClose').onclick = () => closeStorageDialog(el('storageBrowseDialog'));
    el('storageBrowsePickBtn').onclick = () => {
      const picked = browsePath || '/';
      closeStorageDialog(el('storageBrowseDialog'));
      if (typeof browseOnPick === 'function') browseOnPick(picked);
    };
    el('storageBrowseMkdirBtn').onclick = async () => {
      const folder = el('storageBrowseNewFolder').value.trim();
      if (!folder) return;
      const full = (browsePath === '/' ? '' : browsePath) + '/' + folder;
      try {
        await post(`targets/${encodeURIComponent(browseTargetId)}/mkdir`, { path: full });
        el('storageBrowseNewFolder').value = '';
        await loadBrowseDir(full);
      } catch (err) {
        el('storageBrowseMsg').textContent = `新建文件夹失败：${err.message}`;
      }
    };

    // Upload dialog events
    el('storageUploadTarget').onchange = () => {
      const chosen = findTarget(el('storageUploadTarget').value);
      if (chosen) el('storageUploadRemoteDir').value = chosen.config?.base_path || '/';
    };
    el('storageUploadBrowseBtn').onclick = () => {
      const tid = el('storageUploadTarget').value;
      if (!tid) return;
      openBrowseDialog(tid, el('storageUploadRemoteDir').value || '/', picked => {
        el('storageUploadRemoteDir').value = picked;
      });
    };
    el('storageUploadCancel').onclick = () => el('storageUploadDialog').close();
    el('storageUploadForm').onsubmit = async event => {
      event.preventDefault();
      const errEl = el('storageUploadError');
      errEl.textContent = '';
      const ids = uploadPreselected.length > 0
        ? uploadPreselected.map(item => item.id)
        : [...el('storageUploadDatasetPicker').querySelectorAll('input[type=checkbox]:checked')].map(cb => cb.value);
      if (!ids.length) {
        errEl.textContent = '请至少选择一个数据集';
        return;
      }
      const btn = el('storageUploadSubmit');
      btn.disabled = true;
      btn.textContent = '正在加入队列…';
      try {
        const res = await post('jobs', {
          datasets: ids,
          target_id: el('storageUploadTarget').value,
          remote_dir: el('storageUploadRemoteDir').value.trim() || '/',
          upload_mode: el('storageUploadModeSelect').value,
        });
        if (res.failed?.length) {
          errEl.textContent = `已入队 ${res.jobs?.length || 0} 个，失败 ${res.failed.length} 个：`
            + res.failed.map(f => `${f.dataset_id}: ${f.error}`).join('；');
        } else {
          el('storageUploadDialog').close();
          notifyToast(`已加入上传队列 ${res.jobs?.length || ids.length} 个数据集`);
          setBanner(`已提交 ${res.jobs?.length || ids.length} 个上传任务`, 'ok');
        }
        await refreshStatus();
      } catch (err) {
        errEl.textContent = err.message;
      } finally {
        btn.disabled = false;
        btn.textContent = '开始上传';
      }
    };
  }

  // --- modules/storage/dashboard.js ---
  const CATEGORY_ORDER = ['object_storage', 'cloud_drive', 'protocol', 'dataset_hub'];

  const JOB_STATE_META = {
    queued: { label: '等待上传', cls: 'warn' },
    uploading: { label: '上传中', cls: 'primary' },
    paused: { label: '已暂停', cls: 'warn' },
    completed: { label: '已完成', cls: 'ok' },
    failed: { label: '失败', cls: 'err' },
    cancelled: { label: '已取消', cls: '' },
  };

  let activeCategory = 'all';

  // ── Render Global Settings ─────────────────────────────────────────────────

  function renderSettings() {
    const settings = state.settings || {};
    const targets = state.targets || [];
    const enabledEl = el('storageEnabled');
    const autoEl = el('storageAutoUpload');
    const defaultWrap = el('storageDefaultTargetWrap');
    const defaultSel = el('storageDefaultTarget');
    const modeSel = el('storageUploadMode');
    if (enabledEl) enabledEl.checked = settings.enabled === true;
    if (autoEl) {
      autoEl.checked = Boolean(settings.auto_upload);
      autoEl.disabled = settings.enabled !== true;
    }
    if (defaultWrap) {
      defaultWrap.hidden = targets.length === 0;
    }
    if (defaultSel) {
      const options = [new Option('未设置默认目标', '')];
      for (const t of targets) {
        options.push(new Option(`${t.name}（${t.provider_name}）`, t.id));
      }
      defaultSel.replaceChildren(...options);
      defaultSel.value = settings.default_target_id || '';
      defaultSel.disabled = targets.length === 0;
    }
    if (modeSel) {
      modeSel.value = settings.default_upload_mode || 'preserve_tree';
    }
  }

  // ── Render Storage Target Cards ────────────────────────────────────────────

  function presentCategories() {
    const targets = state.targets || [];
    const counts = new Map();
    for (const t of targets) {
      if (!t.category) continue;
      counts.set(t.category, (counts.get(t.category) || 0) + 1);
    }
    const ordered = [];
    for (const key of CATEGORY_ORDER) {
      if (counts.has(key)) ordered.push([key, counts.get(key)]);
    }
    for (const [key, count] of counts.entries()) {
      if (!CATEGORY_ORDER.includes(key)) ordered.push([key, count]);
    }
    return ordered;
  }

  function renderCategoryTabs() {
    const row = el('storageFilterRow');
    const wrap = el('storageCategoryTabs');
    if (!wrap) return;
    wrap.replaceChildren();

    const targets = state.targets || [];
    const present = presentCategories();
    if (!targets.length || !present.length) {
      activeCategory = 'all';
      if (row) row.hidden = true;
      return;
    }
    if (row) row.hidden = false;

    const tabs = [];
    if (present.length === 1) {
      activeCategory = present[0][0];
      tabs.push([present[0][0], CATEGORY_LABELS[present[0][0]] || present[0][0], present[0][1]]);
    } else {
      if (activeCategory !== 'all' && !present.some(([k]) => k === activeCategory)) {
        activeCategory = 'all';
      }
      tabs.push(['all', CATEGORY_LABELS.all, targets.length]);
      for (const [key, count] of present) {
        tabs.push([key, CATEGORY_LABELS[key] || key, count]);
      }
    }

    for (const [key, label, count] of tabs) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'storage-tab' + (activeCategory === key ? ' active' : '');
      btn.dataset.category = key;
      btn.textContent = `${label} (${count})`;
      btn.onclick = () => {
        activeCategory = key;
        renderCategoryTabs();
        renderTargets();
      };
      wrap.append(btn);
    }
  }

  function targetStatusBadge(target) {
    const check = target.last_check;
    if (target.auth_mode === 'oauth2' && !target.oauth_connected) {
      return { text: '待登录授权', cls: 'warn' };
    }
    if (check?.ok) return { text: '已连接', cls: 'ok' };
    if (check && check.ok === false) return { text: '连接异常', cls: 'err' };
    if (target.auth_mode === 'oauth2' && target.oauth_connected) {
      return { text: '已授权', cls: 'ok' };
    }
    return { text: '未验证', cls: '' };
  }

  function renderTargets() {
    const grid = el('storageTargetGrid');
    if (!grid) return;
    grid.replaceChildren();

    const list = (state.targets || []).filter(
      t => activeCategory === 'all' || t.category === activeCategory
    );

    if (!list.length) {
      const empty = document.createElement('div');
      empty.className = 'storage-empty-card';
      const title = document.createElement('h3');
      title.textContent = (state.targets || []).length
        ? '当前分类下暂无存储目标'
        : '尚未配置存储目标';
      const desc = document.createElement('p');
      desc.textContent = '点击右上角「+ 添加存储目标」配置常见网盘、对象存储、WebDAV、SFTP 或 Hugging Face Hub，支持多账号并存。';
      empty.append(title, desc);
      grid.append(empty);
      return;
    }

    for (const target of list) {
      const card = document.createElement('article');
      card.className = 'storage-target-card' + (target.is_default ? ' is-default' : '');

      const head = document.createElement('div');
      head.className = 'storage-card-head';
      const titleWrap = document.createElement('div');
      titleWrap.className = 'storage-card-title';
      const nameSpan = document.createElement('span');
      nameSpan.textContent = target.name;
      titleWrap.append(nameSpan);

      const provBadge = document.createElement('span');
      provBadge.className = 'storage-badge';
      provBadge.textContent = target.provider_name;
      titleWrap.append(provBadge);

      if (target.is_default) {
        const defBadge = document.createElement('span');
        defBadge.className = 'storage-badge primary';
        defBadge.textContent = '默认目标';
        titleWrap.append(defBadge);
      }

      const st = targetStatusBadge(target);
      const statusBadge = document.createElement('span');
      statusBadge.className = 'storage-badge' + (st.cls ? ' ' + st.cls : '');
      statusBadge.textContent = st.text;
      head.append(titleWrap, statusBadge);

      const meta = document.createElement('div');
      meta.className = 'storage-card-meta';
      const summaryLine = document.createElement('div');
      const cfg = target.config || {};
      const detailText = target.last_check?.account
        || (cfg.bucket ? `Bucket: ${cfg.bucket} · ${cfg.endpoint || ''}` : '')
        || (cfg.repo_id ? `Repo: datasets/${cfg.repo_id}` : '')
        || (cfg.host ? `${cfg.username || ''}@${cfg.host}:${cfg.port || 22}` : '')
        || cfg.endpoint
        || '等待配置';
      summaryLine.textContent = detailText;
      meta.append(summaryLine);

      const dirLine = document.createElement('div');
      dirLine.textContent = '默认目录：';
      const code = document.createElement('code');
      code.textContent = cfg.base_path || '/';
      dirLine.append(code);
      meta.append(dirLine);

      if (target.last_check && target.last_check.message) {
        const msgLine = document.createElement('div');
        msgLine.textContent = target.last_check.message;
        if (target.last_check.ok === false) msgLine.style.color = 'var(--red)';
        meta.append(msgLine);
      }

      card.append(head, meta);

      const used = target.last_check?.quota_used;
      const total = target.last_check?.quota_total;
      if (typeof used === 'number' && typeof total === 'number' && total > 0) {
        const pct = Math.min(100, Math.max(0, Math.round((used * 100) / total)));
        const quota = document.createElement('div');
        quota.className = 'storage-quota';
        const qText = document.createElement('div');
        qText.textContent = `空间使用：${formatBytes(used)} / ${formatBytes(total)} (${pct}%)`;
        const bar = document.createElement('div');
        bar.className = 'storage-bar';
        const fill = document.createElement('span');
        fill.style.width = `${pct}%`;
        bar.append(fill);
        quota.append(qText, bar);
        card.append(quota);
      }

      const actions = document.createElement('div');
      actions.className = 'storage-card-actions';

      if (target.auth_mode === 'oauth2') {
        const oauthBtn = document.createElement('button');
        oauthBtn.type = 'button';
        oauthBtn.className = target.oauth_connected ? '' : 'primary';
        oauthBtn.textContent = target.oauth_connected ? '重新授权' : '登录授权';
        oauthBtn.onclick = () => openOAuthDialog(target);
        actions.append(oauthBtn);
      }

      if (!target.is_default) {
        const defBtn = document.createElement('button');
        defBtn.type = 'button';
        defBtn.textContent = '设为默认';
        defBtn.onclick = async () => {
          try {
            await saveSettings({ default_target_id: target.id });
            setBanner(`已将「${target.name}」设为默认上传目标`, 'ok');
          } catch (err) {
            setBanner(err.message, 'error');
          }
        };
        actions.append(defBtn);
      }

      const testBtn = document.createElement('button');
      testBtn.type = 'button';
      testBtn.textContent = '测试连接';
      testBtn.onclick = async () => {
        testBtn.disabled = true;
        testBtn.textContent = '测试中…';
        try {
          const res = await post(`targets/${encodeURIComponent(target.id)}/test`);
          setBanner(`「${target.name}」${res.message || '连接成功'}`, 'ok');
          await refreshStatus();
        } catch (err) {
          setBanner(`「${target.name}」连接失败：${err.message}`, 'error');
          await refreshStatus();
        } finally {
          testBtn.disabled = false;
          testBtn.textContent = '测试连接';
        }
      };
      actions.append(testBtn);

      if (target.capabilities?.browse_dirs) {
        const browseBtn = document.createElement('button');
        browseBtn.type = 'button';
        browseBtn.textContent = '浏览目录';
        browseBtn.onclick = () => openBrowseDialog(target.id, target.config?.base_path || '/', async picked => {
          try {
            await put(`targets/${encodeURIComponent(target.id)}`, {
              name: target.name,
              config: { ...target.config, base_path: picked },
            });
            setBanner(`已更新「${target.name}」默认目录为 ${picked}`, 'ok');
            await refreshStatus();
          } catch (err) {
            setBanner(err.message, 'error');
          }
        });
        actions.append(browseBtn);
      }

      const editBtn = document.createElement('button');
      editBtn.type = 'button';
      editBtn.textContent = '编辑';
      editBtn.onclick = () => openTargetDialog(target);
      actions.append(editBtn);

      const delBtn = document.createElement('button');
      delBtn.type = 'button';
      delBtn.className = 'danger';
      delBtn.textContent = '删除';
      delBtn.onclick = async () => {
        const confirmMsg = `确认删除存储目标「${target.name}」及其保存的凭据？`;
        const confirmDialog = (typeof window !== 'undefined' && typeof window.hcConfirmDialog === 'function')
          ? window.hcConfirmDialog
          : (typeof globalThis !== 'undefined' && typeof globalThis.hcConfirmDialog === 'function'
            ? globalThis.hcConfirmDialog
            : null);
        const confirmed = confirmDialog
          ? await confirmDialog(confirmMsg, { title: '确认删除存储目标', confirmLabel: '确认删除', danger: true })
          : Boolean(typeof window !== 'undefined' && typeof window.confirm === 'function' ? window.confirm(confirmMsg) : false);
        if (!confirmed) return;
        try {
          await del(`targets/${encodeURIComponent(target.id)}`);
          setBanner(`已删除存储目标「${target.name}」`, 'ok');
          await refreshStatus();
        } catch (err) {
          setBanner(err.message, 'error');
        }
      };
      actions.append(delBtn);

      card.append(actions);
      grid.append(card);
    }
  }

  // ── Render Upload Job Queue ────────────────────────────────────────────────

  function renderJobs() {
    const countsWrap = el('storageJobCounts');
    const counts = state.counts || {};
    if (countsWrap) {
      countsWrap.replaceChildren();
      for (const [label, val, cls] of [
        ['上传中', counts.uploading || 0, 'primary'],
        ['等待中', counts.queued || 0, 'warn'],
        ['已完成', counts.completed || 0, 'ok'],
        ['失败', counts.failed || 0, 'err'],
      ]) {
        const badge = document.createElement('span');
        badge.className = 'storage-badge' + (val > 0 && cls ? ' ' + cls : '');
        badge.textContent = `${label} ${val}`;
        countsWrap.append(badge);
      }
    }

    const tbody = el('storageJobRows');
    if (!tbody) return;
    tbody.replaceChildren();
    const jobs = state.jobs || [];
    if (!jobs.length) {
      const tr = document.createElement('tr');
      const td = document.createElement('td');
      td.colSpan = 6;
      td.textContent = '暂无上传任务。可在上方点击「选择本地数据集上传」，或在「数据集管理」页勾选数据集上传。';
      tr.append(td);
      tbody.append(tr);
      return;
    }

    for (const job of jobs) {
      const tr = document.createElement('tr');

      // Col 1: Dataset & format
      const tdDs = document.createElement('td');
      const dsTitle = document.createElement('strong');
      dsTitle.textContent = job.dataset_name || job.dataset_id;
      const dsFmt = document.createElement('div');
      dsFmt.style.fontSize = '11px';
      dsFmt.style.color = 'var(--muted)';
      dsFmt.textContent = `${job.dataset_format || 'MCAP'} · ${job.upload_mode === 'zip_archive' ? 'ZIP 打包' : '保留目录'}`;
      tdDs.append(dsTitle, dsFmt);

      // Col 2: Target & remote path
      const tdTarget = document.createElement('td');
      const tName = document.createElement('div');
      tName.textContent = job.target_name || job.target_id;
      const tPath = document.createElement('div');
      tPath.style.fontSize = '11px';
      tPath.style.color = 'var(--muted)';
      tPath.style.fontFamily = 'ui-monospace, Consolas, monospace';
      tPath.textContent = job.remote_path || job.remote_dir || '/';
      tdTarget.append(tName, tPath);

      // Col 3: State badge
      const tdState = document.createElement('td');
      const meta = JOB_STATE_META[job.state] || { label: job.state, cls: '' };
      const stBadge = document.createElement('span');
      stBadge.className = 'storage-badge' + (meta.cls ? ' ' + meta.cls : '');
      stBadge.textContent = meta.label;
      tdState.append(stBadge);

      // Col 4: Progress & speed
      const tdProg = document.createElement('td');
      tdProg.className = 'storage-progress-cell';
      const bar = document.createElement('div');
      bar.className = 'storage-bar' + (job.state === 'completed' ? ' ok' : job.state === 'failed' ? ' err' : '');
      const fill = document.createElement('span');
      fill.style.width = `${job.percent || 0}%`;
      bar.append(fill);
      const pMeta = document.createElement('div');
      pMeta.className = 'storage-progress-meta';
      const leftSpan = document.createElement('span');
      leftSpan.textContent = `${job.percent || 0}% · ${formatBytes(job.uploaded_bytes)} / ${formatBytes(job.total_bytes)}`;
      const rightSpan = document.createElement('span');
      rightSpan.textContent = job.state === 'uploading' && job.speed_bps > 0
        ? formatSpeed(job.speed_bps)
        : `${job.completed_files || 0}/${job.total_files || 0} 文件`;
      pMeta.append(leftSpan, rightSpan);
      tdProg.append(bar, pMeta);
      if (job.state === 'uploading' && job.current_file) {
        const cur = document.createElement('div');
        cur.style.fontSize = '11px';
        cur.style.color = 'var(--muted)';
        cur.textContent = `当前：${job.current_file}`;
        tdProg.append(cur);
      }

      // Col 5: Notes / Error
      const tdNote = document.createElement('td');
      tdNote.style.fontSize = '12px';
      tdNote.style.color = job.error ? 'var(--red)' : 'var(--muted)';
      tdNote.textContent = job.error || (job.state === 'completed' ? '上传完成' : '');

      // Col 6: Actions
      const tdAct = document.createElement('td');
      const actWrap = document.createElement('div');
      actWrap.style.display = 'flex';
      actWrap.style.gap = '6px';
      actWrap.style.flexWrap = 'wrap';

      const addAct = (label, fn, cls = '') => {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = ('btn-sm ' + cls).trim();
        btn.textContent = label;
        btn.onclick = async () => {
          btn.disabled = true;
          try {
            await fn();
            await refreshStatus();
          } catch (err) {
            setBanner(err.message, 'error');
          } finally {
            btn.disabled = false;
          }
        };
        actWrap.append(btn);
      };

      if (job.state === 'uploading' || job.state === 'queued') {
        addAct('暂停', () => post(`jobs/${encodeURIComponent(job.id)}/pause`));
        addAct('取消', () => post(`jobs/${encodeURIComponent(job.id)}/cancel`), 'danger');
      } else if (job.state === 'paused') {
        addAct('继续', () => post(`jobs/${encodeURIComponent(job.id)}/resume`), 'primary');
        addAct('取消', () => post(`jobs/${encodeURIComponent(job.id)}/cancel`), 'danger');
      } else if (job.state === 'failed' || job.state === 'cancelled') {
        addAct('重试', () => post(`jobs/${encodeURIComponent(job.id)}/retry`), 'primary');
        addAct('删除', () => del(`jobs/${encodeURIComponent(job.id)}`));
      } else if (job.state === 'completed') {
        addAct('删除记录', () => del(`jobs/${encodeURIComponent(job.id)}`));
      }

      tdAct.append(actWrap);
      tr.append(tdDs, tdTarget, tdState, tdProg, tdNote, tdAct);
      tbody.append(tr);
    }
  }

  function renderAll() {
    renderSettings();
    renderCategoryTabs();
    renderTargets();
    renderJobs();
  }

  function bindDashboard() {
    el('storageAddTargetBtn').onclick = () => openTargetDialog();
    el('storageOpenUploadBtn').onclick = () => void openUploadDialog([]);
    el('storageRefreshJobsBtn').onclick = () => void refreshStatus();
    el('storageClearJobsBtn').onclick = async () => {
      try {
        const res = await post('jobs/clear');
        setBanner(`已清理 ${res.removed || 0} 条已结束记录`, 'ok');
        await refreshStatus();
      } catch (err) {
        setBanner(err.message, 'error');
      }
    };

    el('storageEnabled').onchange = async () => {
      try {
        await saveSettings({ enabled: el('storageEnabled').checked });
        setBanner(el('storageEnabled').checked ? '通用上传功能已开启' : '上传总开关已关闭，进行中的任务已暂停', 'ok');
      } catch (err) {
        setBanner(err.message, 'error');
        renderSettings();
      }
    };
    el('storageAutoUpload').onchange = async () => {
      try {
        await saveSettings({ auto_upload: el('storageAutoUpload').checked });
        setBanner(el('storageAutoUpload').checked ? '已开启录制完成后自动上传到默认目标' : '已关闭录制后自动上传', 'ok');
      } catch (err) {
        setBanner(err.message, 'error');
        renderSettings();
      }
    };
    el('storageDefaultTarget').onchange = async () => {
      try {
        await saveSettings({ default_target_id: el('storageDefaultTarget').value || null });
      } catch (err) {
        setBanner(err.message, 'error');
      }
    };
    el('storageUploadMode').onchange = async () => {
      try {
        await saveSettings({ default_upload_mode: el('storageUploadMode').value });
      } catch (err) {
        setBanner(err.message, 'error');
      }
    };
  }

  // --- modules/storage/main.js ---
  // Public hooks must be available as soon as the classic storage script is loaded.
  bindStorageView(renderAll);

  async function init() {
    if (!el('storageSettingsPanel')) return;
    await loadProviders();
    bindDashboard();
    bindTargetEditor();
    bindOAuthDialog();
    window.addEventListener('message', event => {
      if (event.origin !== window.location.origin) return;
      if (event.data?.type !== 'hc-storage-oauth') return;
      if (!handleTargetLoginReply(event)) handleOAuthReply(event);
    });
    bindUploadDialogs();

    await refreshStatus();

    // Poll faster while transfers are active, slower when idle
    const pollTimer = setInterval(() => {
      if (document.hidden) return;
      const activeJobs = (state.counts?.uploading || 0) + (state.counts?.queued || 0);
      const uploadsPage = el('uploads');
      if (activeJobs > 0 || (uploadsPage && !uploadsPage.classList.contains('hidden'))) {
        void refreshStatus();
      }
    }, 2000);
    window.addEventListener('pagehide', () => {
      clearInterval(pollTimer);
      stopWebLoginPolling();
      stopOAuthPolling();
    }, { once: true });
  }

  // Universal public hooks + compatibility shims for app.js recording/datasets integration
  window.storageRefresh = refreshStatus;
  window.storageUploadDatasets = items => openUploadDialog(items);
  window.platformRecordingSelection = async () => ({ mode: 'local' });
  window.platformRecordingStopped = () => { void refreshStatus(); };
  window.platformRecordingStatus = () => {};
  window.platformSyncLocalFormat = () => {};
  window.platformRefreshRecords = () => { void refreshStatus(); };
  window.platformUploadHistory = (id, name, fmt) => openUploadDialog([{ id, name: name || id, format: fmt || 'MCAP' }]);
  window.platformUploadBatch = targets => openUploadDialog(
    (targets || []).map(t => ({ id: t.id || t.identity, name: t.name || t.id || t.identity, format: t.format || t.source_format || 'MCAP' }))
  );

  void init();
})();
