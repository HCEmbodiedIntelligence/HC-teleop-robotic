import { el, findProvider, openStorageDialog, post, refreshStatus } from './model.js';
import { openCenteredPopup, renderLoginWorkspace } from './login_workspace.js';

// Standalone OAuth dialog state
let oauthTarget = null;
let oauthSession = null;
let oauthPollTimer = null;
let oauthPopup = null;
let oauthPopupWatch = null;

// ── Standalone OAuth2 / Embedded Web-Login Dialog (for existing targets) ───

export function stopOAuthPolling() {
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

export function openOAuthDialog(target) {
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

export function bindOAuthDialog() {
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

export function handleOAuthReply(event) {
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
