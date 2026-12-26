import {
  CATEGORY_LABELS,
  closeStorageDialog,
  el,
  findProvider,
  findTarget,
  openStorageDialog,
  post,
  providers,
  put,
  refreshStatus,
  selectedProviderId,
  selectProvider,
  setBanner,
  state,
} from './model.js';
import { openOAuthDialog } from './oauth.js';
import { openCenteredPopup, renderLoginWorkspace } from './login_workspace.js';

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

export function stopWebLoginPolling() {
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

export function openTargetDialog(target = null, presetProviderId = null, presetId = null) {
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

export function bindTargetEditor() {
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

export function handleTargetLoginReply(event) {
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
