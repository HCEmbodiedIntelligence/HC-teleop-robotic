import { findProvider, selectedProviderId } from './model.js';

export function openCenteredPopup(url, name) {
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

export function renderLoginWorkspace(res, targets, popupOpened) {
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
